# RH3D print-ready validation revA

## Fixed architecture

- Product/CV envelope: 500 mm full scale, 50.0 mm at 1:10.
- Transport belt: 650 mm full scale, 65.0 mm at 1:10.
- Outer frame: 940 mm full scale, 94.0 mm at 1:10.
- Minimum classifier dimensions: 10 x 10 x 10 mm; any dimension below 10 mm routes to C.
- Kinematics: three short-roller yaw cassettes per divert module, not overlapping full-width rollers.
- C active yaw: 22.0 deg; D active yaw: 18.0 deg.
- Nominal diametral moving clearance: 0.4 mm.

## Timing

- CV + controller + actuator latency: 0.35 s.
- Travel at 1.0 m/s: 350 mm.
- Full-scale decision buffer: 700 mm.
- Remaining distance margin: 350 mm.

## Automated checks

- RH3D-PRT-011: bbox=180.00x94.00x78.00 mm; valid=True; fits_220=True
- RH3D-PRT-012: bbox=170.00x71.00x15.40 mm; valid=True; fits_220=True
- RH3D-PRT-013: bbox=20.13x65.00x4.93 mm; valid=True; fits_220=True
- RH3D-PRT-021: bbox=140.00x94.00x78.00 mm; valid=True; fits_220=True
- RH3D-PRT-022: bbox=130.00x71.00x15.40 mm; valid=True; fits_220=True
- RH3D-PRT-023: bbox=8.00x88.00x74.00 mm; valid=True; fits_220=True
- RH3D-PRT-024: bbox=116.00x10.00x8.00 mm; valid=True; fits_220=True
- RH3D-PRT-025: bbox=24.00x18.00x14.00 mm; valid=True; fits_220=True
- RH3D-PRT-031: bbox=140.00x94.00x78.00 mm; valid=True; fits_220=True
- RH3D-PRT-032: bbox=130.00x71.00x15.40 mm; valid=True; fits_220=True
- RH3D-PRT-033: bbox=74.00x9.00x4.00 mm; valid=True; fits_220=True
- RH3D-PRT-034: bbox=18.00x18.00x32.00 mm; valid=True; fits_220=True
- RH3D-PRT-041: bbox=210.00x97.50x97.00 mm; valid=True; fits_220=True
- RH3D-PRT-042: bbox=34.00x62.00x33.40 mm; valid=True; fits_220=True
- RH3D-PRT-043: bbox=8.00x54.00x8.00 mm; valid=True; fits_220=True
- RH3D-PRT-044: bbox=8.00x30.00x4.00 mm; valid=True; fits_220=True
- RH3D-PRT-045: bbox=148.00x8.00x3.00 mm; valid=True; fits_220=True
- RH3D-PRT-046: bbox=52.00x34.00x34.00 mm; valid=True; fits_220=True
- RH3D-PRT-051: bbox=210.00x97.50x97.00 mm; valid=True; fits_220=True
- RH3D-PRT-054: bbox=8.00x30.00x4.00 mm; valid=True; fits_220=True
- RH3D-PRT-061: bbox=79.00x180.12x73.13 mm; valid=True; fits_220=True
- RH3D-PRT-071: bbox=79.00x182.08x63.06 mm; valid=True; fits_220=True
- RH3D-PRT-072: bbox=69.00x162.57x24.01 mm; valid=True; fits_220=True
- RH3D-PRT-081: bbox=200.00x94.00x78.00 mm; valid=True; fits_220=True
- RH3D-PRT-082: bbox=190.00x68.00x20.40 mm; valid=True; fits_220=True
- RH3D-PRT-091: bbox=180.00x160.00x9.00 mm; valid=True; fits_220=True
- RH3D-PRT-092: bbox=180.00x76.00x79.00 mm; valid=True; fits_220=True
- RH3D-PRT-093: bbox=180.00x76.00x79.00 mm; valid=True; fits_220=True
- RH3D-PRT-094: bbox=68.00x68.00x10.02 mm; valid=True; fits_220=True
- RH3D-PRT-101: bbox=22.00x22.00x76.00 mm; valid=True; fits_220=True
- RH3D-PRT-102: bbox=190.00x5.00x62.00 mm; valid=True; fits_220=True
- RH3D-PRT-103: bbox=80.00x52.00x70.00 mm; valid=True; fits_220=True
- RH3D-PRT-104: bbox=76.00x4.00x66.00 mm; valid=True; fits_220=True
- side=+1, angle=-22 deg: cassette pair collisions=0; minimum lateral bbox clearance=5.889 mm
- side=+1, angle=-20 deg: cassette pair collisions=0; minimum lateral bbox clearance=6.055 mm
- side=+1, angle=-18 deg: cassette pair collisions=0; minimum lateral bbox clearance=6.264 mm
- side=+1, angle=-16 deg: cassette pair collisions=0; minimum lateral bbox clearance=6.515 mm
- side=+1, angle=-14 deg: cassette pair collisions=0; minimum lateral bbox clearance=6.684 mm
- side=+1, angle=-12 deg: cassette pair collisions=0; minimum lateral bbox clearance=6.763 mm
- side=+1, angle=-10 deg: cassette pair collisions=0; minimum lateral bbox clearance=6.878 mm
- side=+1, angle=-8 deg: cassette pair collisions=0; minimum lateral bbox clearance=7.030 mm
- side=+1, angle=-6 deg: cassette pair collisions=0; minimum lateral bbox clearance=7.218 mm
- side=+1, angle=-4 deg: cassette pair collisions=0; minimum lateral bbox clearance=7.443 mm
- side=+1, angle=-2 deg: cassette pair collisions=0; minimum lateral bbox clearance=7.704 mm
- side=+1, angle=+0 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.000 mm
- side=+1, angle=+2 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.332 mm
- side=+1, angle=+4 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.698 mm
- side=+1, angle=+6 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.393 mm
- side=+1, angle=+8 deg: cassette pair collisions=0; minimum lateral bbox clearance=7.936 mm
- side=+1, angle=+10 deg: cassette pair collisions=0; minimum lateral bbox clearance=7.519 mm
- side=+1, angle=+12 deg: cassette pair collisions=0; minimum lateral bbox clearance=7.143 mm
- side=+1, angle=+14 deg: cassette pair collisions=0; minimum lateral bbox clearance=6.808 mm
- side=+1, angle=+16 deg: cassette pair collisions=0; minimum lateral bbox clearance=6.515 mm
- side=+1, angle=+18 deg: cassette pair collisions=0; minimum lateral bbox clearance=6.264 mm
- side=+1, angle=+20 deg: cassette pair collisions=0; minimum lateral bbox clearance=6.055 mm
- side=+1, angle=+22 deg: cassette pair collisions=0; minimum lateral bbox clearance=5.889 mm
- side=-1, angle=-18 deg: cassette pair collisions=0; minimum lateral bbox clearance=6.264 mm
- side=-1, angle=-16 deg: cassette pair collisions=0; minimum lateral bbox clearance=6.515 mm
- side=-1, angle=-14 deg: cassette pair collisions=0; minimum lateral bbox clearance=6.808 mm
- side=-1, angle=-12 deg: cassette pair collisions=0; minimum lateral bbox clearance=7.143 mm
- side=-1, angle=-10 deg: cassette pair collisions=0; minimum lateral bbox clearance=7.519 mm
- side=-1, angle=-8 deg: cassette pair collisions=0; minimum lateral bbox clearance=7.936 mm
- side=-1, angle=-6 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.393 mm
- side=-1, angle=-4 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.890 mm
- side=-1, angle=-2 deg: cassette pair collisions=0; minimum lateral bbox clearance=9.426 mm
- side=-1, angle=+0 deg: cassette pair collisions=0; minimum lateral bbox clearance=10.000 mm
- side=-1, angle=+2 deg: cassette pair collisions=0; minimum lateral bbox clearance=9.426 mm
- side=-1, angle=+4 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.890 mm
- side=-1, angle=+6 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.393 mm
- side=-1, angle=+8 deg: cassette pair collisions=0; minimum lateral bbox clearance=7.936 mm
- side=-1, angle=+10 deg: cassette pair collisions=0; minimum lateral bbox clearance=7.519 mm
- side=-1, angle=+12 deg: cassette pair collisions=0; minimum lateral bbox clearance=7.143 mm
- side=-1, angle=+14 deg: cassette pair collisions=0; minimum lateral bbox clearance=6.808 mm
- side=-1, angle=+16 deg: cassette pair collisions=0; minimum lateral bbox clearance=6.515 mm
- side=-1, angle=+18 deg: cassette pair collisions=0; minimum lateral bbox clearance=6.264 mm
- RH3D-PRT-011: STEP bbox round-trip delta=0.001522 mm
- RH3D-PRT-042: STEP bbox round-trip delta=0.003236 mm
- RH3D-PRT-061: STEP bbox round-trip delta=0.000000 mm
- RH3D-ASM-040_divert_C_active: STEP bbox round-trip delta=0.000000 mm
- RH3D-ASM-050_divert_D_active: STEP bbox round-trip delta=0.000000 mm
- RH3D-ASM-000 route C: STEP bbox round-trip delta=0.000000 mm

## Limit of validation

BREP validity, print envelopes, STEP round-trip and sampled geometric collisions are checked.
Real torque, friction, product dynamics, servo backlash, FDM shrinkage and slicer profiles still require
a calibration coupon and physical or Gazebo/Shapr3D validation. The 1:10 demonstrator is intended for
demo cargo at least 15 x 15 x 5 mm; it does not physically reproduce a 1 mm scaled minimum parcel.
