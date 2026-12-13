EESchema Schematic File Version 4
EELAYER 30 0
EELAYER END
$Descr A4 11693 8268
encoding utf-8
Sheet 1 1
Title ""
Date ""
Rev ""
Comp ""
Comment1 ""
Comment2 ""
Comment3 ""
Comment4 ""
$EndDescr
$Comp
L Connector_Generic:Conn_01x05 J1
U 1 1 5FB1CD37
P 2750 1150
F 0 "J1" H 2668 725 50  0000 C CNN
F 1 "FRONT" H 2668 816 50  0000 C CNN
F 2 "Connector_Hirose:Hirose_DF13-05P-1.25DSA_1x05_P1.25mm_Vertical" H 2750 1150 50  0001 C CNN
F 3 "~" H 2750 1150 50  0001 C CNN
	1    2750 1150
	-1   0    0    1   
$EndComp
$Comp
L Connector_Generic:Conn_01x05 J2
U 1 1 5FB1D7F9
P 2750 1950
F 0 "J2" H 2668 1525 50  0000 C CNN
F 1 "FRONT_LEFT" H 2668 1616 50  0000 C CNN
F 2 "Connector_Hirose:Hirose_DF13-05P-1.25DSA_1x05_P1.25mm_Vertical" H 2750 1950 50  0001 C CNN
F 3 "~" H 2750 1950 50  0001 C CNN
	1    2750 1950
	-1   0    0    1   
$EndComp
$Comp
L Connector_Generic:Conn_01x05 J3
U 1 1 5FB1DE20
P 2750 2750
F 0 "J3" H 2668 2325 50  0000 C CNN
F 1 "LEFT" H 2668 2416 50  0000 C CNN
F 2 "Connector_Hirose:Hirose_DF13-05P-1.25DSA_1x05_P1.25mm_Vertical" H 2750 2750 50  0001 C CNN
F 3 "~" H 2750 2750 50  0001 C CNN
	1    2750 2750
	-1   0    0    1   
$EndComp
$Comp
L Connector_Generic:Conn_01x05 J4
U 1 1 5FB1E415
P 2750 3550
F 0 "J4" H 2668 3125 50  0000 C CNN
F 1 "FRONT_RIGHT" H 2668 3216 50  0000 C CNN
F 2 "Connector_Hirose:Hirose_DF13-05P-1.25DSA_1x05_P1.25mm_Vertical" H 2750 3550 50  0001 C CNN
F 3 "~" H 2750 3550 50  0001 C CNN
	1    2750 3550
	-1   0    0    1   
$EndComp
$Comp
L Connector_Generic:Conn_01x05 J5
U 1 1 5FB1EDA5
P 2750 4350
F 0 "J5" H 2668 3925 50  0000 C CNN
F 1 "RIGHT" H 2668 4016 50  0000 C CNN
F 2 "Connector_Hirose:Hirose_DF13-05P-1.25DSA_1x05_P1.25mm_Vertical" H 2750 4350 50  0001 C CNN
F 3 "~" H 2750 4350 50  0001 C CNN
	1    2750 4350
	-1   0    0    1   
$EndComp
Text GLabel 5750 2600 2    39   Input ~ 0
GND
Text GLabel 5750 2500 2    39   Input ~ 0
3v3
Text GLabel 5750 2700 2    39   Input ~ 0
SDA
Text GLabel 5750 2800 2    39   Input ~ 0
SCL
$Comp
L Connector_Generic:Conn_01x05 J9
U 1 1 5FB2244B
P 5350 3400
F 0 "J9" H 5268 2975 50  0000 C CNN
F 1 "SHUTDOWNS" H 5268 3066 50  0000 C CNN
F 2 "Connector_Hirose:Hirose_DF13-05P-1.25DSA_1x05_P1.25mm_Vertical" H 5350 3400 50  0001 C CNN
F 3 "~" H 5350 3400 50  0001 C CNN
	1    5350 3400
	-1   0    0    1   
$EndComp
$Comp
L Connector_Generic:Conn_01x04 J8
U 1 1 5FB23B74
P 5350 2700
F 0 "J8" H 5268 2275 50  0000 C CNN
F 1 "I2C" H 5268 2366 50  0000 C CNN
F 2 "Connector_Hirose:Hirose_DF13-04P-1.25DSA_1x04_P1.25mm_Vertical" H 5350 2700 50  0001 C CNN
F 3 "~" H 5350 2700 50  0001 C CNN
	1    5350 2700
	-1   0    0    1   
$EndComp
Text GLabel 3150 1150 2    39   Input ~ 0
GND
Text GLabel 3150 1050 2    39   Input ~ 0
3v3
Text GLabel 3150 1250 2    39   Input ~ 0
SDA
Text GLabel 3150 1350 2    39   Input ~ 0
SCL
Text GLabel 3150 1950 2    39   Input ~ 0
GND
Text GLabel 3150 1850 2    39   Input ~ 0
3v3
Text GLabel 3150 2050 2    39   Input ~ 0
SDA
Text GLabel 3150 2150 2    39   Input ~ 0
SCL
Text GLabel 3150 2750 2    39   Input ~ 0
GND
Text GLabel 3150 2650 2    39   Input ~ 0
3v3
Text GLabel 3150 2850 2    39   Input ~ 0
SDA
Text GLabel 3150 2950 2    39   Input ~ 0
SCL
Text GLabel 3150 3550 2    39   Input ~ 0
GND
Text GLabel 3150 3450 2    39   Input ~ 0
3v3
Text GLabel 3150 3650 2    39   Input ~ 0
SDA
Text GLabel 3150 3750 2    39   Input ~ 0
SCL
Text GLabel 3150 4350 2    39   Input ~ 0
GND
Text GLabel 3150 4250 2    39   Input ~ 0
3v3
Text GLabel 3150 4450 2    39   Input ~ 0
SDA
Text GLabel 3150 4550 2    39   Input ~ 0
SCL
Text GLabel 3150 950  2    39   Input ~ 0
F_XSHUT
Text GLabel 3150 1750 2    39   Input ~ 0
FL_XSHUT
Text GLabel 3150 2550 2    39   Input ~ 0
L_XSHUT
Text GLabel 3150 3350 2    39   Input ~ 0
FR_XSHUT
Text GLabel 3150 4150 2    39   Input ~ 0
R_XSHUT
Text GLabel 5750 3600 2    39   Input ~ 0
R_XSHUT
Text GLabel 5750 3500 2    39   Input ~ 0
FR_XSHUT
Text GLabel 5750 3200 2    39   Input ~ 0
L_XSHUT
Text GLabel 5750 3300 2    39   Input ~ 0
FL_XSHUT
Text GLabel 5750 3400 2    39   Input ~ 0
F_XSHUT
Wire Wire Line
	2950 950  3150 950 
Wire Wire Line
	2950 1050 3150 1050
Wire Wire Line
	2950 1150 3150 1150
Wire Wire Line
	3150 1250 2950 1250
Wire Wire Line
	2950 1350 3150 1350
Wire Wire Line
	2950 1750 3150 1750
Wire Wire Line
	2950 1850 3150 1850
Wire Wire Line
	2950 1950 3150 1950
Wire Wire Line
	2950 2050 3150 2050
Wire Wire Line
	2950 2150 3150 2150
Wire Wire Line
	2950 2550 3150 2550
Wire Wire Line
	3150 2650 2950 2650
Wire Wire Line
	2950 2750 3150 2750
Wire Wire Line
	3150 2850 2950 2850
Wire Wire Line
	2950 2950 3150 2950
Wire Wire Line
	3150 3350 2950 3350
Wire Wire Line
	2950 3450 3150 3450
Wire Wire Line
	3150 3550 2950 3550
Wire Wire Line
	2950 3650 3150 3650
Wire Wire Line
	3150 3750 2950 3750
Wire Wire Line
	2950 4150 3150 4150
Wire Wire Line
	3150 4250 2950 4250
Wire Wire Line
	2950 4350 3150 4350
Wire Wire Line
	3150 4450 2950 4450
Wire Wire Line
	2950 4550 3150 4550
Wire Wire Line
	5550 2500 5750 2500
Wire Wire Line
	5750 2600 5550 2600
Wire Wire Line
	5550 2700 5750 2700
Wire Wire Line
	5750 2800 5550 2800
Wire Wire Line
	5550 3200 5750 3200
Wire Wire Line
	5750 3300 5550 3300
Wire Wire Line
	5550 3400 5750 3400
Wire Wire Line
	5750 3500 5550 3500
Wire Wire Line
	5550 3600 5750 3600
$Comp
L Connector_Generic:Conn_01x05 J10
U 1 1 5FB4245F
P 5350 4200
F 0 "J10" H 5268 3775 50  0000 C CNN
F 1 "IMU_FLOW" H 5268 3866 50  0000 C CNN
F 2 "Connector_Hirose:Hirose_DF13-05P-1.25DSA_1x05_P1.25mm_Vertical" H 5350 4200 50  0001 C CNN
F 3 "~" H 5350 4200 50  0001 C CNN
	1    5350 4200
	-1   0    0    1   
$EndComp
Text GLabel 5750 4000 2    39   Input ~ 0
INT
Text GLabel 5750 4100 2    39   Input ~ 0
CLK
Text GLabel 5750 4200 2    39   Input ~ 0
CS
Text GLabel 5750 4300 2    39   Input ~ 0
DI
Text GLabel 5750 4400 2    39   Input ~ 0
DO
Wire Wire Line
	5750 4400 5550 4400
Wire Wire Line
	5550 4300 5750 4300
Wire Wire Line
	5750 4200 5550 4200
Wire Wire Line
	5550 4100 5750 4100
Wire Wire Line
	5750 4000 5550 4000
$Comp
L Connector_Generic:Conn_01x05 J6
U 1 1 5FB47A14
P 2750 5150
F 0 "J6" H 2668 4725 50  0000 C CNN
F 1 "IMU" H 2668 4816 50  0000 C CNN
F 2 "Connector_Hirose:Hirose_DF13-05P-1.25DSA_1x05_P1.25mm_Vertical" H 2750 5150 50  0001 C CNN
F 3 "~" H 2750 5150 50  0001 C CNN
	1    2750 5150
	-1   0    0    1   
$EndComp
$Comp
L Connector_Generic:Conn_01x06 J7
U 1 1 5FB4BB2C
P 2750 6050
F 0 "J7" H 2668 5525 50  0000 C CNN
F 1 "FLOW" H 2668 5616 50  0000 C CNN
F 2 "Connector_Hirose:Hirose_DF13-06P-1.25DSA_1x06_P1.25mm_Vertical" H 2750 6050 50  0001 C CNN
F 3 "~" H 2750 6050 50  0001 C CNN
	1    2750 6050
	-1   0    0    1   
$EndComp
Text GLabel 3150 4950 2    39   Input ~ 0
GND
Text GLabel 3150 5050 2    39   Input ~ 0
3v3
Text GLabel 3150 5150 2    39   Input ~ 0
SCL
Text GLabel 3150 5250 2    39   Input ~ 0
SDA
Text GLabel 3150 5350 2    39   Input ~ 0
INT
Text GLabel 3150 5750 2    39   Input ~ 0
CLK
Text GLabel 3150 5850 2    39   Input ~ 0
GND
Text GLabel 3150 5950 2    39   Input ~ 0
3v3
Text GLabel 3150 6050 2    39   Input ~ 0
DO
Text GLabel 3150 6150 2    39   Input ~ 0
DI
Text GLabel 3150 6250 2    39   Input ~ 0
CS
Wire Wire Line
	2950 4950 3150 4950
Wire Wire Line
	3150 5050 2950 5050
Wire Wire Line
	2950 5150 3150 5150
Wire Wire Line
	2950 5350 3150 5350
Wire Wire Line
	3150 5750 2950 5750
Wire Wire Line
	2950 5850 3150 5850
Wire Wire Line
	3150 5950 2950 5950
Wire Wire Line
	2950 6050 3150 6050
Wire Wire Line
	3150 6150 2950 6150
Wire Wire Line
	2950 6250 3150 6250
Wire Wire Line
	2950 5250 3150 5250
Text GLabel 5750 1800 2    39   Input ~ 0
SDA
Text GLabel 5750 1900 2    39   Input ~ 0
SCL
$Comp
L Device:R_Small R2
U 1 1 5FB83DE5
P 5500 1650
F 0 "R2" H 5441 1604 50  0000 R CNN
F 1 "4.7K" H 5441 1695 50  0000 R CNN
F 2 "Resistor_SMD:R_0603_1608Metric" H 5500 1650 50  0001 C CNN
F 3 "~" H 5500 1650 50  0001 C CNN
	1    5500 1650
	-1   0    0    1   
$EndComp
$Comp
L Device:R_Small R1
U 1 1 5FB84604
P 5200 1650
F 0 "R1" H 5141 1604 50  0000 R CNN
F 1 "4.7K" H 5141 1695 50  0000 R CNN
F 2 "Resistor_SMD:R_0603_1608Metric" H 5200 1650 50  0001 C CNN
F 3 "~" H 5200 1650 50  0001 C CNN
	1    5200 1650
	-1   0    0    1   
$EndComp
Text GLabel 5750 1500 2    39   Input ~ 0
3v3
Wire Wire Line
	5750 1800 5500 1800
Wire Wire Line
	5500 1800 5500 1750
Wire Wire Line
	5750 1900 5200 1900
Wire Wire Line
	5200 1900 5200 1750
Wire Wire Line
	5200 1550 5200 1500
Wire Wire Line
	5200 1500 5500 1500
Wire Wire Line
	5500 1550 5500 1500
Connection ~ 5500 1500
Wire Wire Line
	5500 1500 5750 1500
$EndSCHEMATC
