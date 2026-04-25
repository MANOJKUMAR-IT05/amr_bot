#!/usr/bin/env python3
import time

class SignalLamp:
    def __init__(self, client):
        self.client = client

        # Slave devices
        self.dev1 = 1
        self.dev2 = 2

        # Registers (0-based)
        self.REG_TRIGGER = 124   # 40125
        self.REG_OUTPUT  = 125   # 40126
        self.REG_STATE   = 126   # 40127

        # Lamp channels (from your working code)
        self.Y1 = 49   # Device 1 = GREEN
        self.Y2 = 50   # Device 1 = YELLOW
        self.Y1_D2 = 49  # Device 2 = RED

        # Values
        self.STATE_ON = 76       # 0x4C
        self.STATE_OFF = 72      # 0x48
        self.TRIGGER = 139       # 0x8B

    def _write(self, device, output, state):
        self.client.write_register(self.REG_OUTPUT, output, slave=device)
        time.sleep(0.01)
        self.client.write_register(self.REG_STATE, state, slave=device)
        time.sleep(0.01)
        self.client.write_register(self.REG_TRIGGER, self.TRIGGER, slave=device)
        time.sleep(0.1)

    def turn_green(self):
        """GREEN = System ON / Idle Ready"""
        self.all_off()
        self._write(self.dev1, self.Y1, self.STATE_ON)

    def turn_yellow(self):
        """YELLOW = Movement / Busy"""
        self.all_off()
        self._write(self.dev1, self.Y2, self.STATE_ON)

    def turn_red(self):
        """RED = Error / Stop / Obstacle"""
        self.all_off()
        self._write(self.dev2, self.Y1_D2, self.STATE_ON)

    def all_off(self):
        """Turn all lights OFF"""
        self._write(self.dev1, self.Y1, self.STATE_OFF)
        self._write(self.dev1, self.Y2, self.STATE_OFF)
        self._write(self.dev2, self.Y1_D2, self.STATE_OFF)
