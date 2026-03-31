# xiao-zigbee-amp

Minimal Zigbee on/off switch for the Seeed Studio XIAO ESP32-C6 using ESP-IDF.

This project currently provides basic switching for an amplifier standby/control line over Zigbee. The control output drives a transistor stage, and the logic is inverted so the amplifier default **on** state means the GPIO output is 0 V.
