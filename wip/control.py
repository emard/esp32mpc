import max31865,ssd1306txt,colorled,pinout
from machine import Pin,Timer,Encoder,PWM

# stirrer step motor control with PWM (step signal)
# PWM on esp32s3 minimal freq is 10Hz
stir = PWM(Pin(pinout.stir_step_pin), freq=100, duty_u16=32768) # duty 0-65535 => 0-100%

# timer_on is periodic timer
timer_on = Timer(1)
# timer_off is one-shot timer
#timer_off = Timer(2)

# this constantl reads rotary quadrature encoder
encoder = Encoder(0, Pin(pinout.encoder_a_pin, Pin.IN), Pin(pinout.encoder_b_pin, Pin.IN))
# this can retrieve encoder value at any time
print(encoder.value())

irq_period_ms=const(1000)

ssd1306txt.init(disp_width=pinout.display_width,disp_height=pinout.display_height,
    scl_pin=pinout.display_scl_pin,sda_pin=pinout.display_sda_pin,
    rst_pin=pinout.display_rst_pin,dc_pin=pinout.display_dc_pin,cs_pin=pinout.display_cs_pin)
ssd1306txt.demo()

colorled.value((5,2,3))


def disp(t:str,rpm:str):
  x0=0
  shty=(0,24,40) # y-location on the screen of sensor model and port number, temperature, humidity, serial
  ssd1306txt.oled.fill_rect(x0,0,x0+128,48,0)
  boldtext=((0,0),(0,1),(1,1),(1,0)) # bold text
  for bold in boldtext: # for bold text
    ssd1306txt.text(t, x0+bold[0], shty[0]+bold[1], 1, 12, 512, 512)
    ssd1306txt.text(rpm, x0+bold[0], shty[1]+bold[1], 1, 12, 512, 512)
  # not bold (normal)
  ssd1306txt.text("°C", x0+62, shty[0], 1)
  ssd1306txt.text("rpm", x0+62, shty[1], 1)
  ssd1306txt.oled.show()

def loop(x):
  t=pt100.temperature
  print(f"{t:.02f}°C")
  disp(f"{t:.02f}",f"{encoder.value():5d}")

pt100=max31865.Max31865(
  bus=pinout.pt100_spi_bus,
  cs=pinout.pt100_cs_pin,
  misoPin=pinout.pt100_miso_pin,
  mosiPin=pinout.pt100_mosi_pin,
  sckPin=pinout.pt100_sck_pin,
  filter_frequency=pinout.pt100_filter_freq)
timer_on.init(mode=Timer.PERIODIC, period=irq_period_ms, callback=loop)

