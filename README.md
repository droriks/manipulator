# Robotic Fish Tail: a 3-RRS Parallel Manipulator

A robotic fish that swims and turns with a tail that moves in 3-D: three servo-driven legs tilt and
raise the tail's platform, and a fourth servo rolls the fin. It runs on ROS 2 on a Raspberry Pi, and an
overhead camera measures how it swims.

![The fish turning in the tank: camera view on the left, tracker overlay on the right](manipulator/docs/images/turn_run11.gif)

**[Read the full project page →](manipulator/README.md)**: pictures, how it works, how to run it, and
results.

The project is in [`manipulator/`](manipulator). The top-level [`Code/`](Code) folder only holds a few
early Python scripts.

## CAD

The SolidWorks parts and assemblies are in [`CAD/Parts/`](CAD/Parts), and exported STLs, DXFs and
reference files are in [`CAD/Exports/`](CAD/Exports). The most recent (final) assembly is
**`3RRS Manipulator O ring.SLDASM`**. The other `3RRS Manipulator*.SLDASM` files (the original, V2 and
V3) are earlier iterations. Open the assembly from inside `CAD/Parts/` so SolidWorks can find its parts.

Built by Dror Kosowsky-Sachs at the UMD Hydrodynamics Lab, advised by Professor Cecilia Huertas-Cerdeira
and Adhiraj Mukhopadhyay, with support from the ASPIRE scholarship.
