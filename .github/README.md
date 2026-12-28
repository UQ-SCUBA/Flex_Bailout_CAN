# Flex Bailout CAN

> **Experimental. Do not dive this.** It is untested rebreather firmware. It has not been
> built into an image, run on a DiveCAN Jr or reviewed.

An unofficial experiment based on [DiveCANHead](https://github.com/QuickRecon/DiveCANHead)
v0.0.4 by Aren Leishman, used under its [MIT licence](../LICENSE). It is not affiliated with
or endorsed by that project. Please don't report problems with this copy there. For normal
use, get the original.

The aim is a "bailout standby" mode for a second, idle rebreather: its oxygen solenoid stays
quiet until the loop PPO2 falls in a way that depth does not explain.

- `main`: v0.0.4 unchanged, plus this page and the [`bailout/`](../bailout/README.md) folder
- `bailout-standby`: the firmware change, in progress

The original project's own README is [here](../README.md).
