# Ball Levitation with PID Control

A ping-pong ball floats inside a vertical tube at the **same height as your hand**. An Arduino reads two ultrasonic sensors and adjusts a fan **16 times a second** using a **3-zone gain-scheduled PID controller**. A lamp glows brighter as the ball rises, making a "touchless lamp".

![Overview](images/overview.png)

This repository holds my **control-systems study** of the open-source air-levitation design from **Politecnico di Milano**, plus a **Tinkercad Circuits re-implementation** of the controller with two bug fixes:

- a first-principles **physics model and transfer function** of the plant;
- an analysis of the **discrete PID**, with anti-windup, derivative-on-measurement, gain scheduling and bumpless transfer;
- **two bugs found** in the reference controller code, and fixed in [`tinkercad/BallLevitationPID_Tinkercad.ino`](tinkercad/BallLevitationPID_Tinkercad.ino).

> **Credit:** the original hardware rig, the `AirBallLevitation.ino` controller and the step-test measurements are from the Politecnico di Milano project by **G. Masciocchi, A. Mirshokraee and S. Šušnjar (2018/19)**. The analysis, modelling, documents and Tinkercad implementation in this repo are mine.

---

## How it works

![Feedback loop](images/feedback_loop.png)

| Step | What happens |
|---|---|
| **Sense** | Each HC-SR04 ping returns an echo time *t* (µs), so d = 0.0343 · t / 2 cm. The hand height is the mean of 3 pings, giving the setpoint **r**. The ball height gives **y**. Both are scaled to % of the 38.5 cm working height. |
| **Decide** | e = r − y, and u = P + I + D, clamped to 0–100 %. The gain set is chosen by which zone of the tube the ball is in. |
| **Act** | `analogWrite(3, u·255/100)`: PWM drives an MJE800 Darlington, which switches a 0–32 V fan supply. |

Loop period **Ts = 62.5 ms (16 Hz)**.

---

## Physics model: why the ball floats

![Physics model](images/physics_model.png)

1. Force balance on the ball (m = 2.7 g, A = πr² = 1.26 × 10⁻³ m²):
   **m·ÿ = Δp·A − m·g**
2. To hover (ÿ = 0) you need **Δp₀ = m·g / A ≈ 21 Pa**.
3. Air escapes through the 2 mm annular gap (44 mm tube, 40 mm ball), where A_gap ≈ 264 mm². Bernoulli gives v = √(2Δp₀/ρ) ≈ 5.9 m/s, so **Q₀ ≈ 1.6 L/s**.
4. Lift ∝ (Q − A·ẏ)². Linearising around Q₀:
   m·δÿ = (2mg/Q₀)(δQ − A·δẏ), so **Y/Q = (2g/Q₀) / [s(s + a)]**, with **a = 2gA/Q₀ ≈ 16 s⁻¹**.
5. Adding the fan's spin-up lag τ gives the plant the PID sees:

   **G(s) ≈ K / [ s · (s + a) · (τs + 1) ]**

**What the model shows:**

- The **1/s pole is an integrator.** The same airflow holds the ball at any height, so the plant has no preferred position. That is why closed-loop feedback is essential.
- The extra lags from air damping and the fan make the loop easy to destabilise. Derivative action supplies the phase lead needed.

---

## Control law: discrete PID

![Control law](images/control_law.png)

```
e[k] = r[k] − y[k]
P[k] = Kp · e[k]
I[k] = I[k−1] + Ki · Ts · e[k]
D[k] = Kd · (y[k−1] − y[k]) / Ts        ← derivative on measurement (no kick on setpoint steps)
u[k] = clamp(P + I + D, 0, 100) %       ← on saturation, I is frozen (anti-windup)
```

### Gain scheduling: three zones of air

![Gain scheduling](images/gain_scheduling.png)

| Zone | Height | Airflow | Kp | Ti (s) | Td (s) | Ki | Kd |
|---|---|---|---|---|---|---|---|
| **A** | 0–18 % | turbulent jet near the fan | 2.10 | 0.80 | 0.015 | 2.63 | 0.032 |
| **B** | 18–64 % | smooth, main working zone | 0.70 | 1.60 | 0.026 | 0.44 | 0.018 |
| **C** | 64–100 % | smooth, very sensitive | 0.74 | 1.60 | 0.015 | 0.46 | 0.011 |

Ki = Kp / Ti and Kd = Kp · Td. The gains started from Ziegler–Nichols (Kp = 0.6·Ku, Ti = Tu/2, Td = Tu/8) and were then hand-tuned.

- **Bumpless transfer.** When the ball crosses a zone boundary, the integrator is re-initialised so u stays continuous:
  `I = u_prev − Kp_new·e − Ki_new·e·Ts − Kd_new·(y_prev − y)/Ts`
- **Safety cut-off.** Above 85 % the fan turns off, so the ball doesn't stick to the top sensor.
- **Setpoint guard.** The hand reading is averaged over 3 pings, and values outside 21–77 % are ignored.

---

## Results (from the original rig)

![Results](images/results.png)

Step test 0 → 70 %, as measured by the original Politecnico di Milano team:

| Metric | Value |
|---|---|
| Rise time (10 → 90 %) | ≈ 1 s |
| Peak oscillation | ≈ 10 %, period ≈ 1.8 s |
| Time to reach 70 % | ≈ 5.5 s, with decaying swings |
| Steady band | ± 5 % around 70 % after ≈ 10 s |

Tracking is best between 50 and 80 %, where the airflow is smooth.

---

## Bugs found in the reference controller, and the fixes

| # | Problem in the reference `AirBallLevitation.ino` | Effect | Fix in `BallLevitationPID_Tinkercad.ino` |
|---|---|---|---|
| 1 | `prevBallPos` is initialised once and **never updated** | D = Kd·(prevBallPos − y)/Ts acts as a spring pulling the ball toward a fixed height (≈ 37.5 %) instead of **damping its velocity** | `prevBallPos = ballPos` every tick, so D is a true velocity brake |
| 2 | The sample time comes from `delay()` padding around variable `pulseIn()` times | The real Ts drifts, while the PID math assumes exactly 62.5 ms | A `millis()`-based fixed frame holds Ts = 62.5 ms |

Other changes in the Tinkercad version:

- zone transitions rewritten as a single `newRegion != region` check, with bumpless re-initialisation for every transition (A↔B↔C, A↔C);
- ultrasonic pings factored into one helper with time-outs and error flags;
- a 16×2 I²C LCD (Tinkercad part) showing r, y, the active zone and fan u %;
- Serial-Plotter output `r: y: u: zone:` for viewing the step response.

### Tinkercad pinout

| Pin | Direction | Connected to |
|---|---|---|
| D9 / D10 | OUT / IN | Hand HC-SR04 TRIG / ECHO, gives setpoint r |
| D4 / D7 | OUT / IN | Ball HC-SR04 TRIG / ECHO, gives height y |
| D3 | PWM | Fan driver (TIP120 / MJE800 Darlington, 30–32 V fan supply) |
| D11 | PWM | Lamp LED via NPN transistor |
| D5 | IN | ON/OFF push-button (10 kΩ pull-down) |
| D2 | OUT | Status LED |
| A4 / A5 | I²C | LCD SDA / SCL |

---

## Hardware (bill of materials for the physical build)

| Part | Job | Qty | Est. ₹ |
|---|---|---|---|
| Arduino Uno (clone) | controller, PWM on pins 3 and 11 | 1 | 550 |
| HC-SR04 ultrasonic sensor | ball and hand distance | 2 | 160 |
| DC fan (hairdryer motor) | actuator, speed ∝ 0–32 V | 1 | 400 |
| DC supply 32 V / 0.7 A | powers the fan | 1 | 450 |
| MJE800 + 25 W resistors | fan switch and current limit | 1 + 2 | 200 |
| RGB LEDs + NPN transistor | lamp | 1 | 80 |
| 20×4 I²C LCD | shows r, y, u | 1 | 450 |
| Diodes, caps, button, LED | spike protection, on/off | set | 60 |
| 9 V battery + clip | Arduino supply | 1 | 70 |
| Tube Ø44 × 500 mm + 40 mm ball | the plant | 1 | 470 |

---

## Documents

- [`docs/Ball_Levitation_with_PID_Explained.pdf`](docs/Ball_Levitation_with_PID_Explained.pdf): 13-page walkthrough covering ultrasonic sensing, physics, transfer-function derivation, P/I/D in plain words, a worked 50 % example, gain scheduling, results and parameter sources.
- [`docs/Ball_Levitation_PID_Summary.pdf`](docs/Ball_Levitation_PID_Summary.pdf): 7-slide summary.

## Possible next steps

- Identify the real fan lag τ and plant gain K from a measured step response. τ ≈ 0.4 s is currently an assumption.
- Faster, less noisy height sensing, such as a VL53L0X time-of-flight sensor, so Kd can be raised.
- A longer tube only 2 mm wider than the ball, for more smooth-flow range.
