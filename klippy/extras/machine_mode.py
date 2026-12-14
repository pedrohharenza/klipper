# Startup machine mode selection
#
# This file may be distributed under the terms of the GNU GPLv3 license.

class MachineMode:
    def __init__(self, config):
        self.mode = config.getchoice('mode', ['printer', 'laser'], 'printer')
    def get_status(self, eventtime):
        return {'mode': self.mode}

def load_config(config):
    return MachineMode(config)
