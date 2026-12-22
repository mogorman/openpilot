"""
Minimal additions for jvePilot on 1.0.
Provides create_wheel_buttons_command so auto-ACC can send ACC_OnOff.
"""

def create_wheel_buttons_command(packer, bus, frame, buttons):
    """Send ACC_OnOff (and other wheel buttons) on CRUISE_BUTTONS."""
    values = {
        "ACC_OnOff": "ACC_OnOff" in buttons,
        "ACC_Cancel": "ACC_Cancel" in buttons,
        "ACC_Resume": "ACC_Resume" in buttons,
        "COUNTER": frame % 0x10,
    }
    return packer.make_can_msg("CRUISE_BUTTONS", bus, values)
