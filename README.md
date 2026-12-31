# Embedded & Robotics Interview Prep

[![License: MIT](https://img.shields.io/badge/License-MIT-34D399?style=flat-square)](LICENSE)
[![Focus](https://img.shields.io/badge/Focus-EE_%7C_Embedded_%7C_ROS_2-38BDF8?style=flat-square)](#)

Concise engineering reference and technical interview drill covering power electronics, PCB layout, embedded firmware (STM32/ESP32), control loops, and ROS 2 mobile robotics.

---

## 1. Communication Protocols Comparison

| Protocol | Wires | Duplex | Max Speed (Typical) | Addressing | Best Use Case |
| :--- | :---: | :---: | :--- | :--- | :--- |
| **UART** | 2 (TX, RX) | Full | 115.2 kbps – 3 Mbps | Point-to-point | Debug serial logs, GPS, HC-06 Bluetooth |
| **I2C** | 2 (SDA, SCL) | Half | 100 kHz / 400 kHz / 1 MHz | 7-bit / 10-bit address | Short-range onboard sensors (BME680, MPU6050) |
| **SPI** | 4 (MOSI, MISO, SCK, CS) | Full | 10 – 50+ MHz | Dedicated CS pin | High-speed displays, SD cards, external ADCs |
| **RS485 (Modbus RTU)** | 2 differential (A, B) | Half | Up to 10 Mbps (short) / 1.2 km | Node ID (1–247) | Noisy industrial AMR/PLC links (24V buses) |
| **CAN** | 2 differential (CANH/L) | Half | 1 Mbps (CAN FD: 5+ Mbps) | Message priority ID | Automotive & multi-node robot actuators |

---

## 2. Power Electronics & PCB Design Essentials

* **Low-Side N-Channel MOSFET Switching (e.g., IRLZ44N):**
  * Use a **logic-level** gate threshold ($V_{GS(th)} \le 2\text{ V}$) when driving directly from 3.3V/5V MCU pins.
  * Add a **100 Ω – 220 Ω gate resistor** to damp ringing and a **10 kΩ gate-to-source pulldown** so the load stays OFF during MCU reset.
  * Always place a **flyback diode** (e.g., 1N5819 Schottky or 1N4007) reverse-biased across inductive loads (DC motors, fans, relays) to clamp $V = L\frac{di}{dt}$ spikes.
* **Buck / Boost Converters (e.g., LM2596, 1S 3.7V → 5V Boost):**
  * Keep the high-$di/dt$ switching loop (input cap → switch → diode → inductor) as tight as possible on the PCB.
  * Separate high-current motor ground returns from analog/sensor ground (star ground or partitioned ground pour) to stop MCU brownout resets.
* **Industrial 12V / 24V Protection Checklist:** Reverse-polarity protection (P-MOSFET or Schottky), TVS diode on external connectors, resettable PTC polyfuse, and galvanic isolation (e.g., isolated MAX485) for off-board buses.

---

## 3. Embedded C / Firmware Essentials (STM32 & ESP32)

```c
// Bitwise register manipulation (standard interview check)
#define BIT(n)          (1U << (n))
#define SET_BIT(r, n)   ((r) |=  BIT(n))
#define CLR_BIT(r, n)   ((r) &= ~BIT(n))
#define TGL_BIT(r, n)   ((r) ^=  BIT(n))
#define CHK_BIT(r, n)   (((r) >> (n)) & 1U)

// ISR shared flag — must be volatile so compiler never caches it in a register
volatile uint8_t encoder_tick = 0;

void EXTI0_IRQHandler(void) {
    encoder_tick = 1; // Keep ISRs short: no printf, malloc, or blocking delays
}
```

* **`volatile`:** Tells the compiler a variable can change outside normal program flow (ISRs, hardware registers, DMA).
* **Polling vs. Interrupt vs. DMA:** Polling burns CPU cycles; interrupts respond asynchronously with low latency; DMA transfers peripheral data (ADC, UART, SPI) directly to RAM with zero CPU intervention per byte.

---

## 4. Control Theory (PID) & ROS 2 Robotics

| Term | Effect on Rise Time | Overshoot | Settling Time | Steady-State Error |
| :---: | :---: | :---: | :---: | :---: |
| **$K_p$ ↑** | Decreases | Increases | Small change | Decreases |
| **$K_i$ ↑** | Decreases | Increases | Increases | Eliminates |
| **$K_d$ ↑** | Minor change | Decreases | Decreases | No effect (amplifies high-freq noise) |

* **Integral Windup:** Clamp the accumulated integral term when actuators saturate (e.g., PWM hitting 100%) to prevent massive overshoot.
* **ROS 2 Core Concepts:**
  * **Topics** (async pub/sub streams like `/scan`, `/odom`) vs. **Services** (sync request/reply) vs. **Actions** (long-running preemptable tasks with feedback like Nav2 `NavigateToPose`).
  * **TF2 Tree:** Standard mobile robot chain: `map → odom → base_link → laser_frame`. `odom → base_link` is smooth but drifts; `map → odom` jumps slightly to correct drift via SLAM/AMCL.
  * **QoS Mismatch Gotcha:** A `Reliable` subscriber will silently receive **zero** messages from a `Best Effort` sensor publisher (common with LiDAR/camera drivers).

---

## 5. Self-Test Interview Questions

<details>
<summary><strong>Q1: Why does an ESP32 randomly reboot when a 12V motor turns on from the same battery?</strong></summary>

Motor startup draws stall current (5–10× nominal), causing a sharp voltage sag on the supply rail and injecting inductive EMI into shared ground traces. Fix: isolate motor and logic power rails, add bulk electrolytic + 100 nF ceramic decoupling right at the ESP32 `VIN/3V3` pins, add a flyback diode across the motor, and route high-current grounds separately to the battery negative terminal.
</details>

<details>
<summary><strong>Q2: Why does I2C require external pull-up resistors while SPI does not?</strong></summary>

I2C uses **open-drain** outputs so multiple devices can share `SDA` and `SCL` safely without shorting `VCC` to `GND` (allowing clock stretching and multi-controller arbitration). Pull-up resistors (typically 4.7 kΩ or 2.2 kΩ) pull the lines HIGH when released. SPI uses **push-pull** drivers, actively driving both HIGH and LOW for much faster rise times.
</details>

<details>
<summary><strong>Q3: In ROS 2 Nav2, why do we keep both a <code>map</code> frame and an <code>odom</code> frame?</strong></summary>

`odom` comes from wheel encoders/IMU—it is locally continuous (safe for closed-loop velocity controllers) but drifts over time. `map` comes from SLAM or AMCL—it is globally accurate but makes discrete correction jumps. Separating them lets local controllers run smoothly while global planning stays drift-free.
</details>

<details>
<summary><strong>Q4: What happens to Fresnel reflection in an optical fiber tip when liquid RI approaches the silica core (~1.468)?</strong></summary>

Normal-incidence Fresnel reflectance is $R = \left(\frac{n_1 - n_2}{n_1 + n_2}\right)^2$. As $n_2 \to n_1$, $R \to 0$ (an index-matched null with very high return loss in dB), and for high-RI oils ($n_2 > 1.468$), reflectance rises again—requiring a multi-layer or calibrated model to resolve ambiguity across the 1.46–1.80 range.
</details>

---

Built by [Ahmed Montaser](https://vhmedofficial.github.io/) &bull; Run `npx vhmedofficial` in any terminal.
