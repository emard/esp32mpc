# controls color onboard led

from machine import Pin
from neopixel import NeoPixel
import pinout

# allocate one neopixel led
pixel=NeoPixel(Pin(pinout.colorled), 1)

# usage
# colorled.value((r,g,b))
def value(v):
  pixel[0]=v
  pixel.write()

value((0,0,0))
