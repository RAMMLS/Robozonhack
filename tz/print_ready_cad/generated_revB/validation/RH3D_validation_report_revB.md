# RH3D print-ready validation revB

## Fixed architecture

- Product/CV envelope: 500 mm full scale, 50.0 mm at 1:10.
- Transport belt: 650 mm full scale, 65.0 mm at 1:10.
- Outer frame: 940 mm full scale, 94.0 mm at 1:10.
- Source PDF minimum: 10 x 10 x 2 mm. Integrated demonstrator rule: conservative 10 x 10 x 10 mm;
  any dimension below 10 mm routes to C.
- Kinematics: six short-roller yaw cassettes per divert module, synchronized by one tie bar.
- C active yaw: 18.0 deg; D active yaw: 14.0 deg.
- Nominal diametral moving clearance: 0.4 mm.

## Timing

- CV + controller + actuator latency: 0.35 s.
- Travel at 1.0 m/s: 350 mm.
- Full-scale decision buffer: 700 mm.
- Remaining distance margin: 350 mm.

## Automated checks

- RH3D-PRT-001: bbox=4.20x65.00x2.40 mm; valid=True; fits_220=True
- RH3D-PRT-002: bbox=34.00x22.00x30.00 mm; valid=True; fits_220=True
- RH3D-PRT-003: bbox=10.00x79.00x10.00 mm; valid=True; fits_220=True
- RH3D-PRT-004: bbox=40.00x10.01x70.40 mm; valid=True; fits_220=True
- RH3D-PRT-011: bbox=180.00x94.00x78.00 mm; valid=True; fits_220=True
- RH3D-PRT-012: bbox=166.00x71.00x16.80 mm; valid=True; fits_220=True
- RH3D-PRT-013: bbox=17.61x65.00x3.91 mm; valid=True; fits_220=True
- RH3D-PRT-021: bbox=140.00x94.00x78.00 mm; valid=True; fits_220=True
- RH3D-PRT-022: bbox=126.00x71.00x16.80 mm; valid=True; fits_220=True
- RH3D-PRT-023: bbox=8.00x88.00x74.00 mm; valid=True; fits_220=True
- RH3D-PRT-024: bbox=116.00x10.00x8.00 mm; valid=True; fits_220=True
- RH3D-PRT-025: bbox=24.00x18.00x14.00 mm; valid=True; fits_220=True
- RH3D-PRT-031: bbox=140.00x94.00x78.00 mm; valid=True; fits_220=True
- RH3D-PRT-032: bbox=126.00x71.00x16.80 mm; valid=True; fits_220=True
- RH3D-PRT-033: bbox=74.00x9.00x4.00 mm; valid=True; fits_220=True
- RH3D-PRT-034: bbox=18.00x18.00x32.00 mm; valid=True; fits_220=True
- RH3D-PRT-041: bbox=210.00x97.50x97.00 mm; valid=True; fits_220=True
- RH3D-PRT-042: bbox=24.50x62.00x33.40 mm; valid=True; fits_220=True
- RH3D-PRT-043: bbox=8.00x54.00x8.00 mm; valid=True; fits_220=True
- RH3D-PRT-044: bbox=8.00x27.00x4.00 mm; valid=True; fits_220=True
- RH3D-PRT-045: bbox=178.00x8.00x3.00 mm; valid=True; fits_220=True
- RH3D-PRT-046: bbox=59.00x40.00x32.50 mm; valid=True; fits_220=True
- RH3D-PRT-047: bbox=23.60x80.00x2.00 mm; valid=True; fits_220=True
- RH3D-PRT-051: bbox=210.00x97.50x97.00 mm; valid=True; fits_220=True
- RH3D-PRT-054: bbox=8.00x27.00x4.00 mm; valid=True; fits_220=True
- RH3D-PRT-061: bbox=79.00x180.43x57.97 mm; valid=True; fits_220=True
- RH3D-PRT-062: bbox=82.00x18.00x56.05 mm; valid=True; fits_220=True
- RH3D-PRT-063: bbox=150.00x100.00x60.00 mm; valid=True; fits_220=True
- RH3D-PRT-071: bbox=79.00x182.28x53.77 mm; valid=True; fits_220=True
- RH3D-PRT-072: bbox=69.00x162.57x24.01 mm; valid=True; fits_220=True
- RH3D-PRT-073: bbox=82.00x18.00x63.97 mm; valid=True; fits_220=True
- RH3D-PRT-074: bbox=120.00x100.00x60.00 mm; valid=True; fits_220=True
- RH3D-PRT-075: bbox=108.00x88.00x14.00 mm; valid=True; fits_220=True
- RH3D-PRT-081: bbox=200.00x94.00x78.00 mm; valid=True; fits_220=True
- RH3D-PRT-082: bbox=188.00x68.00x21.80 mm; valid=True; fits_220=True
- RH3D-PRT-091: bbox=180.00x94.00x78.00 mm; valid=True; fits_220=True
- RH3D-PRT-092: bbox=170.00x71.00x14.40 mm; valid=True; fits_220=True
- RH3D-PRT-093: bbox=56.00x52.00x23.80 mm; valid=True; fits_220=True
- RH3D-PRT-094: bbox=64.00x84.40x34.92 mm; valid=True; fits_220=True
- RH3D-PRT-095: bbox=64.00x16.00x71.74 mm; valid=True; fits_220=True
- RH3D-PRT-096: bbox=74.00x76.00x70.00 mm; valid=True; fits_220=True
- RH3D-PRT-097: bbox=8.00x38.00x8.00 mm; valid=True; fits_220=True
- RH3D-PRT-098: bbox=35.10x68.00x29.41 mm; valid=True; fits_220=True
- RH3D-PRT-099: bbox=60.00x76.00x70.00 mm; valid=True; fits_220=True
- RH3D-PRT-101: bbox=22.00x22.00x76.00 mm; valid=True; fits_220=True
- RH3D-PRT-102: bbox=190.00x5.00x62.00 mm; valid=True; fits_220=True
- RH3D-PRT-103: bbox=80.00x52.00x70.00 mm; valid=True; fits_220=True
- RH3D-PRT-104: bbox=76.00x4.00x66.00 mm; valid=True; fits_220=True
- RH3D-PRT-105: bbox=34.00x38.00x105.00 mm; valid=True; fits_220=True
- side=+1, angle=-18 deg: cassette pair collisions=0; minimum lateral bbox clearance=7.732 mm
- side=+1, angle=-16 deg: cassette pair collisions=0; minimum lateral bbox clearance=7.824 mm
- side=+1, angle=-14 deg: cassette pair collisions=0; minimum lateral bbox clearance=7.957 mm
- side=+1, angle=-12 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.131 mm
- side=+1, angle=-10 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.344 mm
- side=+1, angle=-8 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.597 mm
- side=+1, angle=-6 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.889 mm
- side=+1, angle=-4 deg: cassette pair collisions=0; minimum lateral bbox clearance=9.221 mm
- side=+1, angle=-2 deg: cassette pair collisions=0; minimum lateral bbox clearance=9.591 mm
- side=+1, angle=+0 deg: cassette pair collisions=0; minimum lateral bbox clearance=10.000 mm
- side=+1, angle=+2 deg: cassette pair collisions=0; minimum lateral bbox clearance=9.591 mm
- side=+1, angle=+4 deg: cassette pair collisions=0; minimum lateral bbox clearance=9.221 mm
- side=+1, angle=+6 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.889 mm
- side=+1, angle=+8 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.597 mm
- side=+1, angle=+10 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.344 mm
- side=+1, angle=+12 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.131 mm
- side=+1, angle=+14 deg: cassette pair collisions=0; minimum lateral bbox clearance=7.957 mm
- side=+1, angle=+16 deg: cassette pair collisions=0; minimum lateral bbox clearance=7.824 mm
- side=+1, angle=+18 deg: cassette pair collisions=0; minimum lateral bbox clearance=7.732 mm
- side=-1, angle=-14 deg: cassette pair collisions=0; minimum lateral bbox clearance=7.957 mm
- side=-1, angle=-12 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.131 mm
- side=-1, angle=-10 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.344 mm
- side=-1, angle=-8 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.597 mm
- side=-1, angle=-6 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.889 mm
- side=-1, angle=-4 deg: cassette pair collisions=0; minimum lateral bbox clearance=9.221 mm
- side=-1, angle=-2 deg: cassette pair collisions=0; minimum lateral bbox clearance=9.591 mm
- side=-1, angle=+0 deg: cassette pair collisions=0; minimum lateral bbox clearance=10.000 mm
- side=-1, angle=+2 deg: cassette pair collisions=0; minimum lateral bbox clearance=9.591 mm
- side=-1, angle=+4 deg: cassette pair collisions=0; minimum lateral bbox clearance=9.221 mm
- side=-1, angle=+6 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.889 mm
- side=-1, angle=+8 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.597 mm
- side=-1, angle=+10 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.344 mm
- side=-1, angle=+12 deg: cassette pair collisions=0; minimum lateral bbox clearance=8.131 mm
- side=-1, angle=+14 deg: cassette pair collisions=0; minimum lateral bbox clearance=7.957 mm
- divert neutral unsupported gaps: internal=8.700 mm, end=9.750 mm; both below 10 mm cargo rule
- main module transfer: 0.300 mm clearance per belt/bridge side
- C branch: grounded support/bins verified at z=0.000 mm
- D branch: grounded support/bins verified at z=0.000 mm
- 8-sector sorter: grounded support/bins verified at z=0.000 mm
- guarding/service: grounded support/bins verified at z=0.000 mm
- service zone to C branch plan-view clearance=79.0 mm
- route B: all modeled objects contained over 1560x650 mm foundation; bbox=1560.0x650.0x166.0 mm
- route C: all modeled objects contained over 1560x650 mm foundation; bbox=1560.0x650.0x166.0 mm
- route D: all modeled objects contained over 1560x650 mm foundation; bbox=1560.0x650.0x166.0 mm
- route endpoints: C secondary bin=1; D repack bin=1; sorter sectors=8; manual reject bin=1
- sorter mapping: 8 physical sectors x 50 logical directions = 400 directions
- RH3D-PRT-001: STEP bbox round-trip delta=0.001522 mm
- RH3D-PRT-042: STEP bbox round-trip delta=0.003236 mm
- RH3D-PRT-061: STEP bbox round-trip delta=0.000000 mm
- RH3D-ASM-040_divert_C_active: STEP bbox round-trip delta=0.000000 mm
- RH3D-ASM-050_divert_D_active: STEP bbox round-trip delta=0.000000 mm
- RH3D-ASM-000 route C: STEP bbox round-trip delta=0.000000 mm

## Limit of validation

BREP validity, print envelopes, STEP round-trip and sampled geometric collisions are checked.
Real torque, friction, product dynamics, servo backlash, FDM shrinkage and slicer profiles still require
a calibration coupon and physical or Gazebo/Shapr3D validation. The 1:10 demonstrator is intended for
demo cargo at least 10 x 10 x 10 mm. Eight physical sorter sectors represent 50 logical directions
each (400 directions total); this is a functional demonstrator mapping, not a literal 400-bin sorter.
