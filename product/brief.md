# Product Brief

Track 3 requires a connected software and mechanical concept for classifying
goods before the main sorter and physically routing them to the correct flow.

The project answer is a ROS 2 + Gazebo simulation stand for a single detailed
roller conveyor. The current physics stand is a 90-degree arc with dense
motorized rollers, physical side rails and a contained exit tray. It has three
sequential filtering stages: C for wrong dimensions, D for round-section items,
and B for sortable items.

It is designed to test timing and routing hypotheses:

- Can the classifier finish before the item reaches the actuator?
- What belt speed still leaves enough steering and actuation margin?
- Can long rollers reach 45 degrees before the target item leaves the stage?
- Do physical roller spacing, side rails and the exit tray keep items supported
  and contained during long observation runs?
- How dense can the item stream be before cycle time or jams become unacceptable?
- Which supplied STL objects go to routes B, C and D under the task rules?

The stand deliberately keeps the visual focus on one conveyor, while exposing
the engineering data needed for judging correctness and feasibility.
