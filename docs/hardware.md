# Hardware diagram

**Dashed lines and boxes are assumptions** that still need checking against the
real wiring.

```mermaid
%%{init: {"theme": "base", "themeVariables": {"fontFamily": "Segoe UI, Helvetica, Arial, sans-serif", "lineColor": "#64748b", "edgeLabelBackground": "#f8fafc", "primaryTextColor": "#0f172a"}, "flowchart": {"curve": "basis", "nodeSpacing": 40, "rankSpacing": 70}}}%%
flowchart LR
    subgraph power["⚡ Power"]
        BAT[("🔋 LiPo battery<br/><b>4S · 8000 mAh</b>")]
        SENSE["📟 Mauch PL-100<br/>sensor board"]
        BEC["🔌 Mauch 021<br/>PL 4-14S HYB-BEC"]
    end

    subgraph compute["🧠 Computing and control"]
        CC["🖥️ <b>Jetson Orin Nano</b><br/>ROS 2 + MAVROS"]
        FC["🧭 <b>Cube Orange</b><br/>ArduRover"]
    end

    subgraph sensors["📡 Sensors and radio"]
        CAM(["📷 Intel RealSense<br/>depth camera"])
        GPS(["🛰️ Here3+<br/>GPS / compass"])
        AIR(["📶 Herelink air unit<br/>2 antennas"])
        TEL(["📻 Backup telemetry radio<br/>1 antenna"])
    end

    subgraph drive["⚙️ Skid-steer drive"]
        MC["🎛️ <b>Sabertooth 2x32</b><br/>motor controller"]
        ML{{"🛞 2 x left motors<br/>goBILDA 5203 · 312 RPM · 12 V"}}
        MR{{"🛞 2 x right motors<br/>goBILDA 5203 · 312 RPM · 12 V"}}
    end

    LED["💡 goBILDA LED light"]
    GROUND(("🎮 Herelink<br/>ground<br/>controller"))

    BAT == "14.8 V (4S)" ==> SENSE
    SENSE ==> CC
    SENSE -.-> BEC
    BEC ==> FC
    SENSE ==> MC
    SENSE ==> LED
    CAM -. USB .-> CC
    CC <-- "MAVLink (UART)" --> FC
    GPS -- "CAN bus" --> FC
    GROUND <-. radio .-> AIR
    AIR <-. "MAVLink + RC" .-> FC
    FC -. "output 1: ThrottleLeft" .-> MC
    FC -. "output 2: ThrottleRight" .-> MC
    CC -- telemetry --> TEL
    MC == "channel (left)" ==> ML
    MC == "channel (right)" ==> MR

    classDef power fill:#fee2e2,stroke:#e5484d,stroke-width:2px,color:#450a0a
    classDef compute fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#0b1f4d
    classDef sensor fill:#dcfce7,stroke:#16a34a,stroke-width:2px,color:#052e16
    classDef drive fill:#fef3c7,stroke:#d97706,stroke-width:2px,color:#451a03
    classDef assumed stroke-dasharray: 5 5
    class BAT,SENSE,BEC power
    class CC,FC compute
    class CAM,GPS,AIR,TEL,GROUND sensor
    class MC,ML,MR,LED drive
    class GROUND assumed

    style power fill:#fff5f5,stroke:#fca5a5,color:#991b1b
    style compute fill:#f5f9ff,stroke:#93c5fd,color:#1e3a8a
    style sensors fill:#f4fdf6,stroke:#86efac,color:#14532d
    style drive fill:#fffbeb,stroke:#fcd34d,color:#78350f

    linkStyle 0,1,2,3,4,5 stroke:#e5484d,stroke-width:2.5px
    linkStyle 6,7,8,9,10,11,12,13 stroke:#3b82f6,stroke-width:2.5px
    linkStyle 14,15 stroke:#f59e0b,stroke-width:2.5px
```

**Lines:** 🔴 power · 🔵 data and control · 🟠 motor drive · dashed = not yet confirmed

## To confirm

- Which of Cube outputs 1 and 2 drives the left side
- The Sabertooth DIP switch input mode
- Which Cube ports the Jetson (UART) and the Herelink air unit use, and the UART baud rate
- The backup telemetry radio model
- How the PL-100 feeds the HYB-BEC
