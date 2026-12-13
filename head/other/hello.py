"""
hello.py

    Writes "Hello!" in random colors at random locations on the display.
"""

import random
import utime
import st7789
import tft_config
import vga2_16x32 as font

tft = tft_config.config(1)

WHITE = st7789.WHITE
BLACK = st7789.BLACK
YELLOW = st7789.YELLOW
BLUE = st7789.BLUE
CYAN = st7789.CYAN
GREEN = st7789.GREEN
MAGENTA = st7789.MAGENTA
RED = st7789.RED

def main():
    tft.init()
    tft.fill(BLUE)
    tft.fill_rect(10, 10, 300, 152, BLACK)
    tft.text(font, 'VOLTAGE: 12.3V', 12, 12, WHITE, BLACK)
    tft.text(font, 'STATUS: Connected', 12, 52, GREEN, BLACK)
    tft.text(font, 'IP: 192.168.86.218', 12, 92, YELLOW, BLACK)
    tft.text(font, 'STATE: WP(1)', 12, 132, MAGENTA, BLACK)

main()
