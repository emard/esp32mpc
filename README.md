# ESP32 MPC Model Predictive Control

"esp32mpc.py" is example code for
Model Predictive Control of a heater in a
vessel with some liquid medium. Liquid is
modeled using second order parameters with
delay (SOPDT).

SOPDT parameters have linear dependence on
temperature.

Process t value is time in minutes.
Process y value is temperature in °C.

# Results

Model shows very good precision, stability and
tolerance when MPC parameters are guessed
and slightly different than simulated "real"
plant parameters.

Code plots process y value, target y value,
difference between process and target y
and the heater power.

Code is only tested "dry" as a simulation.
It has not yet been tested on any real plant.

# Micropython

When matplotlib is removed, code works on
esp32s3 micropython. It exectues at a rate of
1 step every 6 seconds which can be acceptable
for real time control.

"wip" is work-in-progress directory to
make up whole controller together. Currently
few pieces are collected but not the real thing...
