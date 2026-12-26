# Davinci+ - an alternative firmware for Davinci Jr. 1.0 and Davinci Jr. 1.0 Pro printers.



**A quick overview of why I decided to take on this project:**

When XYZprinting made the Davinci Jr. line-up, they wanted to make an affordable, easy-to-use gateway into the world of 3D printing for children and adults alike, which I can get behind, but what they did to get there, especially in the cost cutting department was a little bit... greedy.
They locked down filament so you had to use their expensive (and awful quality) filament, which was a pain, but at least you could buy filament, right...
Well, On July 1st 2023, XYZprinting announced it's exit from the 3D-printer business and the closure of it's online shop, and By September 15th 2023 they had planned to end sales of printer units,
so that's it, they would quickly launch a update to open up these printers, no, they didn't, leaving all there 3D printer customers with useless, expensive paperweights, other printers, such as the Davinci 1 had already been hacked at this point, running modified Repetier firmware, but their other less-bought printers suffered this fate.
This brings us to 2026, when I asked the DT department of my secondary school if they had any old machines that they would be willing to give away, and they did, giving me 2 Davinci Jr. 1.0's and 1 Davinci Jr. 1.0 Pro.
Of course I soon found out the reason they where dumping them, so I decided to solve it with my own custom firmware.


**Davinci+ has many useful features, such as:**

* No NFC filament whitelists
* Marlin .gcode, rather than XYZprinting's .3w format
* Executing marlin gcode via USB
* Advanced Z offset calibration
* Advanced Flow ratio controls
* Easy to use interface
* USB uploads via 'mirror SD' option
* Accurate nozzle temperature control


**How to flash the firmware:**

* Download and install the latest BOSSA (a flash programming utility for Atmel's SAM family of flash-based ARM microcontrollers.) [here](https://github.com/shumatech/BOSSA/releases), *thanks Shumatech*
* Switch off and unplug your printer, flipping it onto it's back
* Unplug the toolhead ribbon cable, ensuring to lay it on a non-conductive surface (this is due to the nozzle heating uncontrolably when in SAM-BA bootloader, just unplug it to be safe)
* Unscrew the bottom cover to reveal the main PCB
* locate TP88 and TP89, these will be to the right of the main processor, attached an image of where to look for the two pins

![location of Test pads](https://github.com/Mog-Moder/Davinci-Plus/blob/main/test_pad_location.jpeg?raw=true)

* Get a loose jumper cable, paperclip, or spare wire, and short the two test contacts shown earlier, while they are shorted, plug in the usb, power, and switch on the printer
* The printer should now show two black lines on the LCD, this means it is in bootloader mode
* Go to your PC (plugged via USB into the printer), and open BOSSA, select each serial port until it conects sucessfully and shows 'ATSAM4E8E' at the bottom of the BOSSA window
* Download the latest binary from this repository, just click [here](https://github.com/Mog-Moder/Davinci-plus/releases)
* Select the downloaded .bin file, then check the 'Erase all' and 'Boot to flash' checkboxes in the BOSSA window
* Click Write, then Verify once that is done
* You can now unplug the printer, closing the bottom cover without the cable inside the cover (why would you?), flipping the printer back on its bottom
* Plug back in the printer, and turn it on, **if using a Davinci Jr. 1.0 Pro ENSURE, that you go 'settings > nozzle > select pro' or the nozzle will overheat!**
* Turn off the printer, plug the toolhead ribbon cable back in, then power back on


**How to use:**

* Go to 'settings > Z-offset', and calibrate the Z offset.
* Slice Gcode using [Ultimaker Cura slicer](https://ultimaker.com/software/ultimaker-cura/#downloads) or [Orca Slicer](https://github.com/OrcaSlicer/OrcaSlicer/releases) (my preferred choice), feel free to make your own profiles, but I'll be adding mine too if you wish to use them
* Put Gcode files on SD card via plugging it into your PC, or selecting 'Settings > Usb mode <mirror SD>', where the usb printer will become a mass storage device (this may take some time to show up on your PC), **XYZprinting's .3w files and** [**minimover**](https://github.com/reality-boy/miniMover) **will not work on this firmware**
* Now print from SD, and it'll print


**More cool features to try:**

* Try the advanced Z offset for a better first layer on your prints
* Try calibrate your printer (flow calibration ect.) using [this guide](https://ellis3dp.com/Print-Tuning-Guide/articles/extruder_calibration.html), *thanks Ellis*
* Upgrade your printer's extruder using an "all-metal CNC'd extruder gear replacement for ender-3", make sure to set 'motor dir > Extruder <rev>' if doing so


**Contribution:**

Feel free to contribute useful features, ports to different printers, and patches.
The original firmware files are available from [this HiDrive share](https://my.hidrive.com/share/j8ee51tz13#$/), *thanks modfreakz from soliforum*, or [from the repository](https://github.com/Mog-Moder/Davinci-Plus/tree/main/Original_Firmware/)


**Disclaimer:**

This is my first Github Repository, feel free to comment on what I could do better, and what I did wrong.

AI was used to generate the code - the Ideas, Physical work, research, readme and most reverse engineering was done by me.

I am not to be held accountable for any damage made by using this custom firmware - use with uttermost care.
