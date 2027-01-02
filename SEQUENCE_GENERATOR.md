# Sequence Studio

Edit Nira’s movements in the center of your desktop, watch the robot in RViz
on the left, and follow the generated YAML on the right. RViz opens in its
own window. The sequence tree and YAML editor share a resizable window.

## Start

From a built [Nira desktop workspace](BUILD.md), run

```bash
cd ~/Workspace/colcon_nira/src/ros2_rumblex_nira
source scripts/environment.sh
export ROS_DOMAIN_ID=97
python3 nira_brain/tools/sequence_generator.py
```

Choose an unused ROS domain for the preview. The editor uses Python 3,
Tk and PyYAML. RViz playback also requires the installed `sequence_preview`
executable from `nira_brain`, the Studio launch option from `nira_gazebo`,
and the desktop movement, description and visualization packages.
After updating an existing desktop workspace, rebuild with
`./build.sh --sequential nira_brain nira_gazebo` from the repository root,
then source `scripts/environment.sh` again. Follow the
[resource limits](nira_doc/BUILD_AND_TEST.md) for builds and simulation.

1. Click **RViz** once and place its window on the left. Wait for the model.
2. The default project is a square route. Click **Save + run** or press
   **F5**. For a first experiment, save in a scratch directory outside the
   catalog. Studio writes the YAML and starts a fresh movement preview.
3. Watch the arrow in the tree and the gold highlight in the YAML pane.
   The status line shows the current group, loop passes, file and line.
   Drag the dividers to adjust the panels.
4. Click **Stop** or press **Esc** to end playback. RViz stays open for
   the next run. Closing Studio also shuts down the launch it started.

![Studio following the first pose in an included snippet](nira_doc/validation/images/sequence-studio-live.png)

To open a project directly, use `--gui` with `--input`. For example, try
a loop with anchored parameters or a sequence that uses an external snippet.

```bash
python3 nira_brain/tools/sequence_generator.py --gui --input nira_brain/config/sequences/run_in_a_square.yaml
python3 nira_brain/tools/sequence_generator.py --gui --input nira_brain/config/sequences/dance_standard.yaml
```

## Edit and save

- **New** starts with a one-second hold. Edit `name` in the YAML pane and
  choose **Apply YAML**. **Open** loads a named sequence and its dependencies.
- Select an action to see its parameters. Double-click a value or press Enter
  to edit it. The YAML updates immediately. Positions use metres, durations
  use seconds, pose angles use degrees and walking yaw rates use radians per second.
- **+ Block** inserts after the selection. Its **Presets** tab loads a new
  route or dance. Use **↑**, **↓**, **Copy** and **−** to reorder, duplicate
  and remove blocks. Keep at least one action in each list.
- Edit the right pane directly for triggers, new fields, inline lists or
  grouped actions. Press **Ctrl+Enter** to apply the complete file before
  switching files. Use **Ctrl+Z** and **Ctrl+Y** to undo and redo.
- **Save** or **Ctrl+S** writes changed files, including shared snippets and
  variable files. Each file is replaced atomically. Studio checks for external
  changes before saving. Keep a copy of experiments that should stay separate
  from the catalog. A shared snippet edit affects every sequence using it.

During playback, turn off **Follow** to inspect another block without automatic
scrolling. Edits take effect on the next run. The player finishes the version
it loaded at startup. After structural edits the status line continues to show
the original playback location and block highlighting resumes on the next run.
Highlighting works inside Studio’s YAML pane. An external editor can reload
saved files but receives no cursor updates.

## Loops, snippets and variables

Select adjacent actions in one list with Shift and choose **Loop**. Enter the
repeat count. Edit `times` on the loop row later. Studio keeps the loop compact
in the YAML and shows each pass during playback.

Choose **Snippet → Extract selection to new snippet** to move selected actions
into a new file. Save it under a subdirectory such as `snippets/`. Studio
inserts the relative `include` and writes both files on Save. Use **Snippet →
Include existing snippet** to reuse a file. Expand the include and select a
child action to edit the snippet in place.

For example, save this named sequence as `demo.yaml` and create
`snippets/nod.yaml` beside it in the indicated subdirectory.

```yaml
name: demo
variables:
  kCount: &count 2
actions:
  - movement:
      name: SEQUENCE_STAND_UP
      duration_s: 1.5
  - loop:
      times: *count
      actions:
        - include: snippets/nod.yaml
        - hold_pose_s: 0.3
```

The snippet has its own variable scope.

```yaml
variables:
  kDuration: 0.6
actions:
  - body_pose:
      duration_s: "${kDuration}"
      head_orientation: {pitch: 5}
  - body_pose:
      duration_s: "${kDuration}"
      head_orientation: {}
```

Select **Variables** to tune a definition. Keep the anchor prefix when editing
a value such as `&count 2`. YAML aliases such as `*count` are local to one file.
For shared values, add `imports: [variables/common.yaml]` to the file that uses
them and reference the whole value with `"${variableName}"`. The file selector
above the YAML pane lists all loaded documents. See the
[sequence format](nira_brain/config/sequences/README.md) for the action schema,
reference rules and expansion limits.

## Playback scope and troubleshooting

Studio uses Nira’s C++ sequence parser and movement handler. The arrow advances
when the handler dispatches the next group. Audio, speech, camera and system
actions are skipped, so their delays are absent. Sensor-dependent movements may
abort without input. The preview uses offline servos and dedicated
`/sequence_studio/` movement topics. It does not test physical balance or contacts.

If Studio reports that offline movement is unavailable, check the terminal
and start **RViz** from Studio. To manage RViz in a separate terminal, use
the same environment and ROS domain and run the following command instead
of clicking **RViz**.

```bash
ros2 launch nira_gazebo visualization_rviz.launch.py sequence_studio:=true
```

If the brain rejects the file, check the terminal for the parser diagnostic.
Save checks project structure and references. The runtime validates action
details when playback starts.

For a nominal top-down route preview without ROS, run
`python3 nira_brain/tools/sequence_generator.py --offline`. The
[offline designer and CLI guide](nira_brain/tools/README.md) covers the
self-contained YAML subset and Python recipe API.
