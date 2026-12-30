# 5DOF-Robotic-Arm

> [!CAUTION]
PLEASE REVIEW [DISCLAIMER.md](DISCLAIMER.md) BEFORE ATTEMPTING TO REPLICATE THIS PROJECT

This repository is for my very first Hack Club Blueprint Grant Submission, along with anyone else who wants to watch my progress and build their own 5DOF robot arm.

<img width="962" height="609" alt="image" src="https://github.com/user-attachments/assets/eb163aab-5981-4cd4-a040-13229c3ef69d" />

## Overview
* ESP32-S3
* A4988 Drivers
* Nema 17 Stepper Motors
* 25:1 Strain Wave Gearbox *Credit to @user_454693624 over on Makerworld (More Details in CAD Directory)*

## WHY?
This is the first passion project of mine that I have actually pursued. I love engineering, building computers, and 3d printing. All these hobbies have led to this monstrosity of an endeavour. This arm is meant to be modular, easily printable, and fairly inexpensive for hobbyists to build on their own and tinker with. This project has definitely challenged me in ways I couldn't imagine. I started, naive to the oncoming money pit that the thing would become. That's why I am so thankful to the amazing folks over at Blueprint and Hackclub for supporting students in their pursuit of engineering.

## How Does it Work?
This 5DOF Arm is powered by 5 NEMA 17 34mm 0.35A 12V 1.8deg Stepper Motors that you can find at many online stores, such as StepperOnline or, in my case, Adafruit. The joints in the shoulder, elbow, and wrist pitch axis all use the same gearbox and housing assemblies, making for simpler printing and a common attachment point for new structural designs. You might notice there is no end effector piece on this Arm, and that is intentional. The PCB has two servo headers that can be utilized for many different Griper or Claw style designs, or maybe a suction cup or magnet, who knows the possibilities. The PCB is also made for simple installations, simply requiring you to insert your ESP32, motor drivers, servos, etc.

## How To Use It?
One of the major design philosophies behind this project was to build a platform that could be used to test different control mechanisms. As I wrote in the blueprint submission page, I plan to attempt control with a BCI device if I can get my hands on one. To set up the arm, compile and upload the firmware with Arduino IDE, and plug the board into the PCB. I suggest running the code over USB to get a serial output, this will provide you with an IP which you can go to and control the Arm over wifi with the device of your choice. *Note you must replace the SSID and PASSWORD fields with your wifi credentials to let the board connect to wifi. The web GUI is fairly straightforward with multiple ways of interacting with the arm, whether that be individual joint movements or Cartesian Coordinates, though the IK solver has not been refined enough yet for that system to work as intended.

## PCB: Schematic, Footprints, and Renders

#### Schematic:
<img width="1062" height="749" alt="Screenshot 2026-01-27 102541" src="https://github.com/user-attachments/assets/86389e11-1177-4303-8996-0659032e04ff" />

#### Footprint:
<img width="965" height="816" alt="image" src="https://github.com/user-attachments/assets/955d6193-e27b-4eb8-aa61-b39d2a3e9dc2" />

#### Render:
<img width="869" height="643" alt="image" src="https://github.com/user-attachments/assets/620fcf4e-95f3-493a-a69b-95185a7a1e88" />

## More Photos:

<img width="781" height="742" alt="Screenshot 2026-01-28 140021" src="https://github.com/user-attachments/assets/c353ee2e-f34b-496f-9570-aac1c028840c" />


<img width="771" height="734" alt="Screenshot 2026-01-28 135939" src="https://github.com/user-attachments/assets/59233af7-fb49-4f1c-8400-0e40f64d8fab" />


<img width="1080" height="730" alt="Screenshot 2026-01-28 140131" src="https://github.com/user-attachments/assets/d2ffbec3-97b4-4ba7-a5b6-1ed30e95d7f8" />


<img width="1043" height="756" alt="Screenshot 2026-01-28 140314" src="https://github.com/user-attachments/assets/6e7d29d7-6ad4-4e51-9e61-8e6f6d02f31a" />


<img width="925" height="700" alt="Screenshot 2026-01-28 140333" src="https://github.com/user-attachments/assets/b2b7930c-504c-4e36-a40b-eb1c5e2adcd3" />


## BOM
| Item                                                    | Quantity   | Total Price ($)   | Link                                                                                                                                                                     |
|:--------------------------------------------------------|:-----------|:------------------|:-------------------------------------------------------------------------------------------------------------------------------------------------------------------------|
| Self-Sourced                                            |            |                   |                                                                                                                                                                          |
| Screws - Assorted M3                                    | 2240       | Self-Sourced      |                                                                                                                                                                          |
| Bearing - 6807 2RS                                      | 5          | Self-Sourced      | [Link](https://www.amazon.com/XIKE-6807-2RS-Bearings-35x47x7mm-Pre-Lubricated/dp/B09D2ZHNPH/ref=sr_1_4)                                                                   |
| Microcontroller - ESP32                                 | 1          | Self-Sourced      | [Link](https://www.aliexpress.us/item/3256809776335245.html)                                                                                                              |
| Electronics (Exluding PCB)                              |            |                   |                                                                                                                                                                          |
| Stepper motor - NEMA-17 size - 200 steps/rev, 12V 350mA | 5          | 70.00             | [Link](https://www.google.com/search?q=NEMA+17+stepper+motor)                                                                                                            |
| Stepper Motor Driver - A4988                            | 5          | 3.66              | [Link](https://www.aliexpress.us/item/3256808219893938.html)                                                                                                              |
| Limit Switch                                            | 3          | 0.41              | [Link](https://www.lcsc.com/product-detail/C50395955.html)                                                                                                               |
| Buck Converter - 12v to 5v, 5A                          | 1          | 2.98              | [Link](https://www.aliexpress.us/item/3256810527502423.html)                                                                                                              |
| Wire Connectors - JST xh 2.54 2Pin 10pcs                | 1          | 1.39              | [Link](https://www.aliexpress.us/item/3256808413328991.html)                                                                                                              |
| Wire Connectors - JST xh 2.54 4Pin 10pcs                | 1          | 1.86              | [Link](https://www.aliexpress.us/item/3256808413328991.html)                                                                                                              |
| Wire - General Purpose 28 Gauge Wire                    | 1          | 9.28              | [Link](https://www.aliexpress.us/item/3256805264336680.html)                                                                                                              |
| Heat Shrink Tubing - 5mm ID, 5M                         | 1          | 3.28              | [Link](https://www.aliexpress.us/item/3256806019046145.html)                                                                                                              |
| Power Supply - DC12V 8A                                 | 1          | 15.43             | [Link](https://www.aliexpress.us/item/3256801543468653.html)                                                                                                              |
| Hardware                                                |            |                   |                                                                                                                                                                          |
| Extrutions - 150mm 2020 T-slot Extrutions 4pcs          | 4          | 18.05             | [Link](https://www.aliexpress.us/item/3256808366074196.html)                                                                                                              |
| Screws - M4x10 Countersunk                              | 4          | 0.02              | [Link](https://jlcmc.com/product/s/E02/EDLJ/din-7991-gb-t-70.3-hex-socket-countersunk-head-screw)                                                                        |
| Screws - M4x16 BHCS                                     | 8          | 0.09              | [Link](https://jlcmc.com/product/s/E02/EDLG/iso-7380-hex-socket-button-head-screw)                                                                                       |
| T-Nuts - M4 20 Series Profile                           | 12         | 0.09              | [Link](https://jlcmc.com/product/s/T02/TPAA/m3-m4-m5-t-nut-20-series-aluminum-profile-fasteners)                                                                         |
| Heat Inserts - M3x4x5                                   | 100        | 4.18              | [Link](https://www.aliexpress.us/item/3256807712431371.html)                                                                                                              |
| NEMA 17 Strain Wave Gearbox (OpenSource) BOM            |            |                   | [Link](https://makerworld.com/en/models/1303481-nema-17-strain-wave-gearbox#profileId-1336298)                                                                           |
| Bearings  - 6706 2RS                                    | 5          | 4.35              | [Link](https://www.aliexpress.us/item/3256806677694798.html)                                                                                                              |
| Bearings - 605ZZ                                        | 10         | 0.99              | [Link](https://www.aliexpress.us/item/3256801622664412.html)                                                                                                              |
| Bearings - 4mm Balls                                    | 200        | 6.28              | [Link](https://www.aliexpress.us/item/3256807297992129.html)                                                                                                              |
| PCB Components                                          |            |                   |                                                                                                                                                                          |
| Capacitor - 100uF 16V Capacitor                         | 5          | 0.70              | [Link](https://www.lcsc.com/product-detail/C31190.html)                                                                                                                  |
| Capacitor - 0.1uF Capacitor                             | 5          | 0.67              | [Link](https://www.lcsc.com/product-detail/C1620282.html)                                                                                                                  |
| Capacitor - 47uF                                        | 1          | 0.90              | [Link](https://www.lcsc.com/product-detail/C3540.html)                                                                                                                   |
| Capacitor - 1000uF                                      | 2          | 1.33              | [Link](https://www.lcsc.com/product-detail/C31154.html)                                                                                                                  |
| Screw Terminal - 2 Pin                                  | 3          | 1.04              | [Link](https://www.aliexpress.us/item/2251832049646879.html)                                                                                                              |
| Schottky Diode - 1N5819                                 | 2          | 0.06              | [Link](https://www.lcsc.com/product-detail/C2132.html)                                                                                                                   |
| Female Pin Headers - 1x22                               | 2          | 0.80              | [Link](https://www.lcsc.com/product-detail/C474775.html)                                                                                                                 |
| Female Pin Headers - 1x8                                | 10         | 0.59              | [Link](https://www.aliexpress.us/item/3256804116522266.html)                                                                                                              |
