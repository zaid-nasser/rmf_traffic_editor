# Blender maps for Open-RMF

This fork extends `rmf_building_map_tools` and Traffic Editor for Blender scenes.
It exports static Gazebo models and an editable building map, with per-model
thumbnails and a top-down floorplan. The accompanying map-server change
publishes the hybrid layer for Cartesian levels without a standard drawing.

## Environment

The development setup used Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim 8,
Blender 5.3.1 and the Traffic Editor 1.9.2 source baseline. This is a
development configuration, not a compatibility guarantee. The converter
uses Blender's embedded Python and NumPy. Blender must be on PATH or passed
via `--blender /path/to/blender`.

Start from a Jazzy environment with colcon, rosdep and RMF dependencies.
Clone this fork into `$WS/src/rmf_traffic_editor` and check out the
Blender integration branch. Use a fresh terminal for the build.

```bash
export WS="$HOME/rmf_ws"  # change to your workspace
cd "$WS"
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src/rmf_traffic_editor --ignore-src --rosdistro jazzy -y
colcon build --base-paths src/rmf_traffic_editor --symlink-install \
  --packages-up-to rmf_building_map_tools rmf_traffic_editor
source install/setup.bash
ros2 pkg prefix rmf_building_map_tools
ros2 run rmf_building_map_tools blender_to_building_map --help
```

Check that the prefix points into your workspace. Source the workspace in
each new terminal. Install the helper once from the checkout:

```bash
mkdir -p "$HOME/.local/bin"
chmod +x "$WS/src/rmf_traffic_editor/tools/rmf_map.py"
ln -s "$WS/src/rmf_traffic_editor/tools/rmf_map.py" "$HOME/.local/bin/rmf-map"
export PATH="$HOME/.local/bin:$PATH"
rmf-map --help
```

If the link already exists, inspect it with `readlink -f` before changing it.

## Input and scale

The current exporter uses four exact Blender collection names:

- `01 Architecture | observed`
- `02 Architecture | inferred extents`
- `03 Workstations and storage`
- `04 Ceiling panels and daylight`

Place mesh objects directly in an allowed collection. The nearest eligible
EMPTY ancestor groups parts into one model. Keep reconstruction aids such as
camera paths and point clouds outside the selected collections. Adjust
`COLLECTIONS` in the exporter for a different scene schema.

Set the scale in meters per Blender unit. Divide a known physical distance by
the matching distance in the scene. The example uses an already metric scene.
Material support covers constant colors and opacity, not arbitrary shader
graphs. The projected floorplan is a drawing aid, not a validated occupancy map.

## Export and edit

```bash
cd "$WS"
rmf-map new example "$HOME/example.blend" --scale 1.0
rmf-map list
rmf-map check example
rmf-map open example
```

The default folder is `$WS/maps/example` when WS is set and RMF_MAPS_DIR is
unset. Use `rmf-map --root /path/to/maps new ...` for another root. Add
`--edit` to open a successful export immediately. Existing names are
protected. Use a fresh name for a replacement export, and preserve annotated
maps separately. Opening an existing YAML by absolute path also works.

The helper invokes the ROS converter. It leaves color selection to the
converter unless explicitly requested. Only pass `--color-source` if
**both** the active ROS command and the Blender-side exporter support it.
The ROS command can also be used independently:

```bash
ros2 run rmf_building_map_tools blender_to_building_map \
  "$HOME/example.blend" "$WS/maps/another_example" --scale 1.0
```

On Linux the helper reads the saved thumbnail path key from Traffic Editor.
If no key exists, open Traffic Editor normally once, choose Edit → Preferences
→ Thumbnail Path, select a valid thumbnails directory and exit normally.
For each local catalog, the helper starts an editor with temporary Qt
settings. Open a separate process for each map. Save map edits normally.
Preference changes in that temporary session are discarded. The selected
catalog applies to the whole process. Catalogs are not merged.

## Generate simulation outputs

In Traffic Editor, select L1 and Graph 0, connect reachable vertices with
lanes, name your destinations, and save. For a simulated robot, set
`spawn_robot_name` and `spawn_robot_type` on a connected starting waypoint.
Use a case-sensitive robot name matching the fleet config and a model type
available to Gazebo. Configure a reachable charging waypoint if required.

```bash
MAP="${RMF_MAPS_DIR:-$WS/maps}/example"
YAML="$MAP/reconstruction.building.yaml"
ros2 run rmf_building_map_tools building_map_generator gazebo \
  "$YAML" "$MAP/reconstruction.world" "$MAP/models"
ros2 run rmf_building_map_tools building_map_generator nav \
  "$YAML" "$MAP/nav_graphs"
```

Inspect the generated world and graph 0. Keep the local `models/`, `drawings/`
and `thumbnails/` directories with their YAML. The robot model, fleet adapter,
simulation launcher and dashboard are separate runtime dependencies.
A new named map does not replace a running simulation's configured map.

## Smoke test before release

1. Export a small scene you have permission to share. Confirm colors, dimensions,
   local model URIs and face normals in collision meshes.
2. Open two different maps with the helper. Confirm each reads its own
   thumbnails and the global Traffic Editor preference stays unchanged.
3. Save a lane, reopen the YAML, generate the world and graph, then test with
   physics running. Check the floorplan alignment in RViz and the robot pose.
4. Open an unmodified demo map in the normal editor and verify the standard
   drawing still renders. Repeat the build on a clean machine before release.
