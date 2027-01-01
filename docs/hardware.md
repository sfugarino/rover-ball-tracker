# Hardware diagram

**Dashed lines and boxes are assumptions** that still need checking against the
real wiring.

```mermaid
flowchart LR
    subgraph power["Power"]
        BAT["LiPo battery<br/>4S, 8000 mAh"]
        SENSE["Mauch PL-100<br/>sensor board"]
        BEC["Mauch 021<br/>PL 4-14S HYB-BEC"]
    end

    subgraph compute["Computing and control"]
        CC["NVIDIA Jetson Orin Nano<br/>ROS 2 + MAVROS"]
        FC["Cube Orange<br/>ArduRover"]
    end

    subgraph sensors["Sensors and radio"]
        CAM["Intel RealSense depth camera"]
        GPS["Here3+ GPS / compass"]
        AIR["Herelink air unit<br/>2 antennas"]
        TEL["Backup telemetry radio<br/>1 antenna"]
    end

    subgraph drive["Skid-steer drive"]
        MC["Sabertooth 2x32<br/>motor controller"]
        ML["2 x left motors<br/>goBILDA 5203, 312 RPM, 12 V"]
        MR["2 x right motors<br/>goBILDA 5203, 312 RPM, 12 V"]
    end

    LED["goBILDA LED light"]
    GROUND(("Herelink<br/>ground controller"))

    BAT -- power --> SENSE
    SENSE -- power --> CC
    SENSE -.-> BEC
    BEC -- power --> FC
    SENSE -- power --> MC
    SENSE -- power --> LED

    CAM -. USB .-> CC
    CC <-- "MAVLink (UART)" --> FC
    GPS -- "CAN bus" --> FC
    GROUND <-. radio .-> AIR
    AIR <-. "MAVLink + RC" .-> FC

    FC -. "output 1: ThrottleLeft" .-> MC
    FC -. "output 2: ThrottleRight" .-> MC
    CC -- telemetry --> TEL
    MC -- "channel (left)" --> ML
    MC -- "channel (right)" --> MR

    classDef assumed stroke-dasharray: 5 5
    class GROUND assumed
```

## To confirm

- Which of Cube outputs 1 and 2 drives the left side
- The Sabertooth DIP switch input mode
- Which Cube ports the Jetson (UART) and the Herelink air unit use, and the UART baud rate
- The backup telemetry radio model
- How the PL-100 feeds the HYB-BEC
