
# ScaffoldWatch — Connected Prototype (CIE 448 | Gate G2)

**Course:** CIE 448 IoT Systems Engineering (Fall 2026) — Zewail City of Science and Technology  
**Team:** Group 1 (Team 01)  
**Team Members & Contributions:**
- **Ahmed Essam:** System architecture, ESP32 firmware, DSP signal processing, alert rule engine, and JSON data contracts.
- **Abdelrahman Adel:** Hardware selection, sensor mounting, wiring, load/tilt calibration, and verification test execution.
- **Mohamed Gadwal:** Embedded web dashboard, user inspection workflow (`ack` / `inspect` / `close`), and planned Phase 2 (G3) Mosquitto/InfluxDB/Node-RED backend.

---

## 1. Overview
ScaffoldWatch is an IoT-based stability and load monitoring prototype for laboratory scaffold models. It locally acquires tilt, dynamic vibration, and load measurements, triggers immediate audible/visual alarms independent of network connectivity, and provides a web-based dashboard for safety supervisors to monitor conditions and manage inspection workflows.

*Note: This Gate G2 release implements the standalone connected ESP32 node with a local Wi-Fi SoftAP web dashboard and REST/JSON interface. TLS 1.2 encryption, Mosquitto MQTT broker ACLs, InfluxDB time-series storage, and Telegram notifications are scheduled for Gate G3.*

---

## 2. Repository Structure
```text
├── firmware/
│   └── scaffoldwatch_g2/
│       └── scaffoldwatch_g2.ino     # Main ESP32 firmware (DSP, local rules, ring buffer, Web UI)
├── tests/
│   └── verify_g2_requirements.py    # Automated HTTP/JSON verification & CSV logger (R1, R2, R3, R4, R11)
├── docs/
│   └── CIE448_Team01_G2_Report.pdf  # Gate G2 progress report
├── .gitignore
└── README.md
