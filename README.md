# ESP32-C3 based Nixie-Clock
## Small descrption
#### It's a ESP32C3 based nixie clock, which works on Soviet IN12 nixie tubes. Powers via USB-C and also have a backlight which is optional. The project has 2 PCB's and schematics. The first one is main PCB whith nixie tubes, another one is for backlight.
## About hardware
#### To build this project you will need(clock PCB):
+ 6 IN12 nixie tubes
___
+ ESP32C3
+ K155ИД1/SN74141
+ **74HCT595**(which supports TTL and CMOS logic)
___
+ 13009 transistor
+ BC846 transistor
+ 6 MMBTA92 transistor
+ 6 MMBTA42 transistor
+ AO3400 mosfet
___
+ HER106G diode
___
+ 220 uH inductance SMD 12,3×12,3mm
____
+ 4,7 uf 400V capacitor D6.3 pitch 2.5
+ 100uf 35V capacitor SMD D6.3
+ 10 uf capacitor SMD 0805
+ 4 100nf capacitor SMD 0805
___
+ 19 10kohm resistor SMD 0805
+ 6 1Mohm resistor SMD 0805
+ 5 1kohm resistor SMD 0805
+ 2 100 ohm resistor SMD 0805
+ 470 ohm resistor SMD 0805
+ 470 kohm trimmer resistor 
+ 0 ohm resistor SMD0805(if you don't have switch)
___
+ SMD toggle switch
___
#### For backlight(backlight PCB's):
+ 3 backlight pcb's 
+ 6 WS2812B-V5W
+ 6 100nf capacitor 
+ 6 4pin female headers
___
### Assembly guide:
#### Solder all the SMD parts first, then THT parts, at this point I recommend to check the 180V step-up convertor, and adjust the voltage with R6. After this solder the backlight pcbs(follow the orientation left-right), at the end solder the nixie tubes. When you finished it you can flash it via USB-C(and also power it).
+ If you dont wan't to place the backlight:
  - Short the pins with wires as shown on the picture(red and black lines)
  - **If you will not do this LED's will not work**
<img src="https://github.com/Xvertor/ESP32C3_IN12_nixie_clock/blob/3f3702422fc9f68b37886370f9630eff4a192642/withoutbacklight.jpg" alt="Описание" width="400">

## About software
#### I'll be honest I wrote the code with AI, but it gave me a good result. To setup the clock you firtsly need to flash it, then connect to it via their own WIFI(SSID and password shown in the code example below). After you connected to it, enter in your browser their setup IP address which is **10.12.12.1**, setup and connect it to your own Wifi. You can reach them on your Wifi network with IP address that you can read from serial port(you can also try **http://in12-clock.local** but on some networks it didn't work). You can also setup them(the way I reccomend) with putting your Wifi's SSID, password and time zone(example below), then read their IP address in serial port.   
```cpp
const char* ssid     = "";
const char* password = "";
const int8_t  DEFAULT_UTC_QUARTERS = 1 * 4;  // UTC offset in 15-minute steps: +1 h = 4, -5 h = -20
const uint8_t DEFAULT_EU_DST       = 1;      // 1 = +1 h automatically in summer (European dates)

// Setup access point: started when there is no saved network or it cannot be reached.
const char* AP_SSID = "IN12-Clock";
const char* AP_PASS = "in12clock";       // at least 8 characters, empty = open network
const IPAddress AP_IP(10, 12, 12, 1);    // http://10.12.12.1
```
