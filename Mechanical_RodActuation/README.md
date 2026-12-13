# Rod Actuation (Mechanical)

This folder has the CAD, drawings, and design files for the linear stage that slides FoosPGA's goalie rod. The stage moves the rod side to side so the goalie can get in front of the ball, and it needs to cover its full travel in about 100 ms. Off-the-shelf linear actuators that fast were way over our student budget, so I designed and built our own out of aluminum extrusion and 3D printed parts.

<p align="center">
  <img src="images/v2_build.jpg" width="45%" alt="Version 2 linear stage mounted on the foosball table">
  <img src="images/v2_assembly.png" width="50%" alt="Version 2 CAD assembly">
</p>

## Blocking a shot

Video of the Version 2 stage blocking a shot: [watch on Google Drive](https://drive.google.com/file/d/1Ahwail-u7em3bweGSIf3e8ezzEB0pEan/view?usp=sharing)

## Version 2 (current)

Version 2 is the one mounted on the table right now. It's made up of these main parts:

- **V-slot rail and gantry plate:** a V-slot extrusion with a V-slot gantry plate that rolls along it on 4 bearings.
- **Motor mount:** a bracket that bolts to one end of the extrusion and holds the drive motor.
- **Idler end with tensioner:** the other end holds a metal idler axle. The tensioner screw moves the axle itself to adjust tension.
- **Belt drive:** a toothed belt runs from the motor to the idler. The belt ends pass through the carriage, the teeth are overlapped so they lock together, and then they're zip tied in place.

The drive motor is a [StepperOnline DSY-RS400L2A2-M17S](https://www.omc-stepperonline.com/dsy-series-400w-rs485-dc-servo-motor-24-70vdc-1-27nm-3000rpm-17-bit-incremental-encoder-ip65-dsy-rs400l2a2-m17s), a 400 W DC servo motor (24-70 VDC, 1.27 Nm, 3000 rpm) with a 17-bit encoder.
- **Rod clamp:** sits on the carriage and grips the goalie rod so it moves with the stage.

| Motor mount | Idler end and tensioner | Rod clamp |
| :---: | :---: | :---: |
| <img src="images/v2_motor_mount.png" width="260"> | <img src="images/v2_idler_tensioner.png" width="260"> | <img src="images/v2_rod_clamp.png" width="260"> |

## Version 1

Version 1 was the first build. It used a standard 8020 extrusion with a 3D printed platform riding on it, and two-piece end blocks at each end that held the motor and the idler.

<p align="center">
  <img src="images/v1_build.jpg" width="35%" alt="Version 1 linear stage on the bench">
  <img src="images/v1_assembly.png" width="60%" alt="Version 1 CAD assembly">
</p>

<p align="center">
  <img src="images/v1_end_mounts.png" width="55%" alt="Version 1 motor and idler end blocks">
</p>

## What changed from Version 1 to Version 2

- **Rail and carriage:** I swapped the 3D printed platform and 8020 extrusion for a V-slot extrusion and a V-slot gantry plate. The printed platform had some wobble and more friction, while the gantry plate rides on 4 bearings, so it moves a lot smoother.
- **Tensioner:** in Version 1 the tensioner screw created distance by pushing the end block away from the extrusion. Apart from bending parts, this also made the length of the whole stage shift slightly, which made it harder to keep it running. In Version 2 the screw adjusts the axle instead, so the stage stays a set length and I can still tension the belt easily.
- **Axle:** the Version 1 idler axles were 3D printed in PLA and would snap. Version 2 uses a metal axle that won't break as easily.
- **End mounts:** the boxy two-piece end blocks were replaced with bolt-on brackets that attach to the side of the extrusion.
- **Rod connection:** Version 2 adds a clamp on the carriage that holds the goalie rod directly.

## Design targets

- Full travel in about 100 ms
- Low cost, built mostly from extrusion and 3D printed parts instead of off-the-shelf actuators
- Has to keep up with the FPGA and camera, which are aiming for under 10 ms from camera frame to motor movement
