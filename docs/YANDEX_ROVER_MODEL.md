# User-supplied rover model in Webots

The new `pedestrian_navigation/worlds/yandex_walkway.wbt` uses the supplied `yandex-delivery-rover.zip` appearance, rather than the historical TurtleBot3. The original GLB is preserved in `protos/assets/original_model.glb`; conversion hashes and dimensions are in `model_provenance.json`. Webots Mesh accepts OBJ/STL/DAE, so the GLB was converted to OBJ and simplified from 1,029,536 to 24,000 triangles.

This is an **appearance plus approximate differential-drive physics proxy**, not a calibrated Yandex vehicle. The archive has one untextured mesh, no articulated wheels, physical dimensions, mass, motor parameters or license metadata. Original GLB Y-up coordinates were converted to ENU and scaled to a declared visual bounding box of 0.64 x 0.48 x 0.65 m. The planning circle radius is 0.40 m, enclosing its horizontal rectangle. These are experiment assumptions, not manufacturer specifications.

Two hidden/underbody motor wheels have radius 0.08 m and separation 0.42 m; two low-friction caster supports stabilize the approximate chassis. The six wheels in the supplied mesh remain visual geometry. The same proxy, world, 0.30 m/s maximum speed, acceleration limits, planner parameters and initial states are used by both modes. Actual poses come from Webots physics rather than commanded integration.

The historical TurtleBot world/configuration and all published results remain available. Results across different robot proxies must not be pooled as one treatment comparison. New responsive pedestrian runs use a separate development dataset.

References: [Webots Mesh](https://cyberbotics.com/doc/reference/mesh), [Webots HingeJoint](https://cyberbotics.com/doc/reference/hingejoint).
