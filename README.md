# Steel NC1 Converter for SolidCraft

**Public preview.** Tested on Windows with SolidCraft desktop v0.47.0. [Download v0.2.5](https://github.com/DCB-ENG/solidcraft-nc1-plugin/releases/tag/v0.2.5).

The Steel NC1 Converter exports a selected solid from the open SolidCraft design, a steel member from a STEP file, or a plate from a STEP or DXF file. It uses the converter core's geometry checks and audited DSTV coordinates.

## Install on SolidCraft desktop

1. In SolidCraft v0.47.0, open **Preferences → Plugins → Install plugin** and select `SolidCraft_DSTV_Plugin_v0.2.5.zip`. Accept the replacement prompt when updating an older copy.
2. Approve the **nc1** folder for output and a separate read/write **step-cache** folder. SolidCraft takes a fresh STEP snapshot of the selected body on each review and export. The snapshots stay in that folder and can be cleared when you finish.
3. Approve the plugin's **file** and **plugin** command groups for the live workflow. The manifest lists the exact commands it uses to resolve the selected body, identify the current design revision, look up the plugin's approved snapshot folder and export the solid to STEP. If you use the file commands, set **drawings** to the folder containing your STEP and DXF files.

## Export the selected part

1. Select one member in the viewport or the Browser. A face on the member or a component with one solid body also works. For a component with several bodies, expand it and select the body.
2. In **Weldments → Steel NC1 Converter**, choose **Review Selected Part**, then **Run**. Check the selected body name, profile, length, origin and face directions. Review uses the open design, including unsaved edits.
3. With the same member selected, choose **Export Selected Part to NC1**. **Part mark** names the output file, **Steel grade** is the material designation, and **Quantity** is the number of identical pieces. Select **ProCAM contours** for profiled RHS/SHS ends. **ProCAM tube header angles (preview)** writes four five-row AK blocks. The header records the outside corner radius and the signed angles of both ends. Each oblique AK end segment records its through-wall tilt and uses the long edge of the bevel as its reference. This preview requires a tube with continuous walls and no additional machining. Check the resulting end geometry in ProCAM before using it in production.
4. Confirm the orientation and select **Run**. Export rechecks the current selection and geometry and saves `<part_mark>.nc1` in **nc1**. Reusing a part mark targets the same file.

## Convert a drawing file

Use **Review STEP File** or **Review DXF File**. Enter the filename relative to **drawings**, such as `part.step`. **Part in file** is the part index in the drawing. Leave it at zero for a single part or to list the parts in a multi-part drawing. For DXF, confirm the units, plate thickness in millimetres and exact cutting layer. For several layers, enter a JSON list such as `["CUT","HOLES"]`.

After reviewing, use **Export STEP File** or **Export DXF File** with the same input and part. Each export processes one part and refuses unverifiable geometry. A complex drawing can exceed SolidCraft's file-transfer or command limits. The interactive SI drag editor and batch ZIP workflow are available in the standalone converter.
