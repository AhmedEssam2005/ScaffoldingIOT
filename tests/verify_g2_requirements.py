"""
ScaffoldWatch — G2 Automated Verification & Evidence Collector
Tests G1 Requirements:
  - R1: Tilt static accuracy (<= 0.5 deg over 0-10 deg)
  - R2: Load accuracy (<= 0.5 kg over 0-10 kg) & zero offset drift
  - R3: Dashboard / API end-to-end delivery latency (<= 5.0 s across 30 messages)
  - R4: Local alarm activation latency (<= 3.0 s)
  - R11: Sensor disconnect / fault visibility (null fields, never zero)

Usage:
  1. Connect laptop Wi-Fi to "ScaffoldWatch-Node01" (password: 12345678)
  2. Run: python verify_g2_requirements.py
"""

import time
import csv
import statistics
import urllib.request
import json
from datetime import datetime

NODE_URL = "http://192.168.4.1"


def fetch_telemetry():
    t0 = time.perf_counter()
    with urllib.request.urlopen(f"{NODE_URL}/api/telemetry", timeout=3.0) as resp:
        raw = resp.read().decode("utf-8")
    rtt_ms = (time.perf_counter() - t0) * 1000.0
    return json.loads(raw), rtt_ms


def send_cmd(query):
    with urllib.request.urlopen(f"{NODE_URL}{query}", timeout=3.0) as resp:
        return resp.read().decode("utf-8")


def test_r3_telemetry_latency(samples=30):
    print("\n--- Running R3: Dashboard Telemetry Delivery Latency (30 samples) ---")
    latencies = []
    rows = []
    for i in range(samples):
        data, rtt_ms = fetch_telemetry()
        latencies.append(rtt_ms)
        rows.append([i + 1, data["seq"], data["uptime_s"], round(rtt_ms, 2), data["sensor_valid"]])
        time.sleep(0.35)

    max_ms = max(latencies)
    avg_ms = statistics.mean(latencies)
    passed = max_ms < 5000.0
    print(f"R3 Result: Avg = {avg_ms:.1f} ms | Max = {max_ms:.1f} ms | Target <= 5000 ms -> {'PASS' if passed else 'FAIL'}")

    with open("evidence_r3_latency.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["sample", "seq", "uptime_s", "round_trip_ms", "sensor_valid"])
        w.writerows(rows)


def test_r1_tilt_accuracy():
    print("\n--- Running R1: Static Tilt Accuracy Check ---")
    print("Set fixture to 0.0 deg and press Enter to set reference angle...")
    input()
    print("Response:", send_cmd("/cmd?c=ref"))
    time.sleep(2.0)

    test_angles = [0.0, 2.5, 5.0, 7.5, 10.0]
    results = []
    max_err = 0.0

    for ref in test_angles:
        input(f"Tilt fixture to {ref:.1f} deg on X-axis, wait 3s for settling, then press Enter...")
        readings = []
        for _ in range(10):
            d, _ = fetch_telemetry()
            if d["tilt_x_deg"] is not None:
                readings.append(d["tilt_x_deg"])
            time.sleep(0.2)
        mean_val = statistics.mean(readings)
        err = abs(mean_val - ref)
        max_err = max(max_err, err)
        results.append([ref, round(mean_val, 3), round(err, 3)])
        print(f"  Ref: {ref:.1f} deg | Measured Mean: {mean_val:.3f} deg | Error: {err:.3f} deg")

    passed = max_err <= 0.5
    print(f"R1 Result: Max Error = {max_err:.3f} deg (Target <= 0.5 deg) -> {'PASS' if passed else 'FAIL'}")

    with open("evidence_r1_tilt.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["reference_deg", "measured_mean_deg", "abs_error_deg"])
        w.writerows(results)


def test_r2_load_accuracy():
    print("\n--- Running R2: Load Cell Calibration & Step Verification ---")
    input("Ensure load platform is empty, then press Enter to Tare...")
    print("Response:", send_cmd("/cmd?c=tare"))
    time.sleep(1.5)

    cal_kg = float(input("Place calibration weight on platform and enter mass in kg (e.g. 5.0): "))
    print("Response:", send_cmd(f"/cmd?c=cal&v={cal_kg}"))
    time.sleep(1.5)

    steps = [0.0, 2.0, 5.0, 8.0, 10.0, 5.0, 0.0]
    results = []
    max_err = 0.0

    for known in steps:
        input(f"Place {known:.1f} kg on platform, wait for settling, then press Enter...")
        readings = []
        for _ in range(10):
            d, _ = fetch_telemetry()
            if d["load_kg"] is not None:
                readings.append(d["load_kg"])
            time.sleep(0.2)
        mean_kg = statistics.mean(readings)
        err = abs(mean_kg - known)
        max_err = max(max_err, err)
        results.append([known, round(mean_kg, 3), round(err, 3)])
        print(f"  Known: {known:.2f} kg | Measured: {mean_kg:.3f} kg | Error: {err:.3f} kg")

    passed = max_err <= 0.5
    print(f"R2 Result: Max Error = {max_err:.3f} kg (Target <= 0.5 kg) -> {'PASS' if passed else 'FAIL'}")

    with open("evidence_r2_load.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["known_kg", "measured_mean_kg", "abs_error_kg"])
        w.writerows(results)


def test_r4_alarm_latency():
    print("\n--- Running R4: Local Alarm Latency Verification ---")
    input("Ensure system is in NORMAL state (alert_state == 0), then press Enter...")
    d0, _ = fetch_telemetry()
    if d0["alert_state"] != 0:
        print("Warning: System is not in normal state! Clear fault/load first.")
        return

    input("Press Enter at the EXACT moment you apply a critical step (> 2.0 deg tilt or > 9.0 kg load)...")
    t_step = time.perf_counter()
    latency_s = None

    while time.perf_counter() - t_step < 6.0:
        d, _ = fetch_telemetry()
        if d["alert_state"] == 2:
            latency_s = time.perf_counter() - t_step
            break
        time.sleep(0.1)

    if latency_s is not None:
        passed = latency_s <= 3.0
        print(f"R4 Result: Critical Alarm Triggered in {latency_s:.2f} s (Target <= 3.0 s) -> {'PASS' if passed else 'FAIL'}")
    else:
        print("R4 Result: Alarm did not trigger within 6.0 s -> FAIL")


def test_r11_fault_visibility():
    print("\n--- Running R11: Fault Visibility (Null on Disconnect, Never Zero) ---")
    input("Unplug MPU6050 SDA/SCL or HX711 DT wire, wait 1.5s, then press Enter...")
    d, _ = fetch_telemetry()
    print(f"sensor_valid={d['sensor_valid']} | mpu_ok={d['mpu_ok']} | hx_ok={d['hx_ok']}")
    print(f"tilt_x_deg={d['tilt_x_deg']} | load_kg={d['load_kg']}")
    passed = (not d["sensor_valid"]) and (d["tilt_x_deg"] is None or d["load_kg"] is None)
    print(f"R11 Result: Explicit null fault reported without masking as 0 -> {'PASS' if passed else 'FAIL'}")


if __name__ == "__main__":
    print(f"ScaffoldWatch G2 Test Harness | {datetime.now().isoformat()}")
    while True:
        print("\nSelect Test:")
        print("  1. R3  — Telemetry Delivery Latency (30 messages)")
        print("  2. R1  — Static Tilt Accuracy (0–10 deg)")
        print("  3. R2  — Load Calibration & Step Accuracy")
        print("  4. R4  — Local Alarm Latency (<= 3 s)")
        print("  5. R11 — Sensor Disconnect Fault Visibility")
        print("  0. Exit")
        choice = input("Choice: ").strip()
        if choice == "1":
            test_r3_telemetry_latency()
        elif choice == "2":
            test_r1_tilt_accuracy()
        elif choice == "3":
            test_r2_load_accuracy()
        elif choice == "4":
            test_r4_alarm_latency()
        elif choice == "5":
            test_r11_fault_visibility()
        elif choice == "0":
            break
