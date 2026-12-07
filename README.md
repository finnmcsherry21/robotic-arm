# FM arm

Control page for the FM-6 desktop arm. Six joints and a gripper. The picture moves even when the arm is not plugged in.

![FM-6 control page](screenshot.png)

**Try it:** https://finnmcsherry21.github.io/robotic-arm/

You can also open `web/index.html` in Chrome to play with the picture. Moving the real arm needs that web link, in Chrome or Edge.

## Hook up the arm

1. Install the Arduino IDE. Open `firmware/fm_mega/fm_mega.ino`. Board: **Arduino Mega 2560**. Upload.
2. On the green driver shield, leave all the little microstep jumpers (MS1, MS2, MS3) fitted. The 4th motor (J4) uses the A-axis jumpers on D12 and D13.
3. Stand the arm straight up. Plug USB into the Mega in the base. Turn on motor power at the control box.
4. On the page, press Connect, pick the Mega, then Enable.

E-STOP (or the space bar) cuts the motors. The red button on the box still cuts power by itself.

The sliders stay inside the real joint limits. Home is straight up. Ready reaches forward. Save stores poses in this browser. Download keeps a file you can Load later.

If a joint runs backwards, open the sketch, change that joint's `1` to `-1` in `DIR_SIGN`, and upload again.

The Mega treats its power-on pose as straight up. It does not use the angle sensors, and the USB cable has to go to the Mega, not the small board in the control box.
