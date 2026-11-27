# Steel NC1 Converter for SolidCraft

**Public preview — v0.3.8.** Tested on Windows with SolidCraft desktop 0.49.1. [Download v0.3.8](https://github.com/DCB-ENG/solidcraft-nc1-plugin/releases/tag/v0.3.8).

The Steel NC1 Converter adds DSTV/NC1 workflows to SolidCraft. It can export supported solids from an open SolidCraft design, review or convert supported STEP members and STEP/DXF plates, and import supported NC1 geometry as editable SolidCraft parts.

This is experimental fabrication software. Review the profile, dimensions, face orientation, hole positions, end geometry and generated output in the intended downstream CAM workflow before using it for manufacture.

## Install

1. Download `SolidCraft_DSTV_Plugin_v0.3.8.zip` from the [release page](https://github.com/DCB-ENG/solidcraft-nc1-plugin/releases/tag/v0.3.8).
2. In SolidCraft, open **Preferences → Plugins → Install plugin** and select the ZIP. Accept the replacement prompt if updating an older copy.
3. Approve the requested folders. Exporting a selected body uses an **nc1** output folder and a separate read/write **step-cache** folder for temporary STEP snapshots. File-based import or conversion uses an approved **drawings** folder.
4. Approve the plugin's requested **file** and **plugin** commands for the selected-body workflow. See the installed plugin's manifest for the exact permissions. Temporary snapshots can be cleared from the approved cache folder when no longer needed.

## Export a selected SolidCraft part to NC1

1. Select a supported body in the viewport or Browser. A face on that body, or a component containing one solid body, can also be selected. For a multi-body component, select the specific body.
2. Open **Weldments → Steel NC1 Converter → Review Selected Part** and run the review. Verify the selected body, profile, length, origin and working-face directions. Review uses the current open design, including unsaved changes.
3. Choose **Export Selected Part to NC1**. Enter the part mark, steel grade and quantity, then confirm the orientation and output location.
4. Run the export. The part mark names the output `.nc1` file; reusing that part mark targets the same file.

**Tube geometry:** Contour and header-angle compatibility options for profiled RHS/SHS ends are experimental. The header-angle preview is intended for eligible continuous-wall tubes without additional machining. Check the end cuts and any bevel interpretation in the destination CAM software before production.

## Import an NC1 file as an editable part

In **Import NC1 as Part**, choose a file from the approved drawings folder, review the available options and click **Run**.

The v0.3.8 preview supports selected cases involving plates, rectangular and square hollow sections, channels, angles, and UB/UC I-sections. I-section import includes supported planar end mitres and matching through-flange bevel records. Supported mitres and round through-holes remain editable.

Optional **Skip SI text marking** and **Skip KO/PU layout marking** controls default to off. Skipped records remain in the part's source data. Unsupported compound mitres, separate weld-preparation bevels and other unhandled machining are refused rather than silently approximated.

For file picking on Windows, the v0.3.8 ZIP also includes a **Browse NC1** launcher.

## Review and convert STEP or DXF files

Use **Review STEP File** or **Review DXF File** for supported input geometry. Enter a filename relative to the approved drawings folder and select the part to review. For DXF, confirm the units, plate thickness and cutting layer. The converter can then export the reviewed supported part as NC1.

Large or complex files may exceed SolidCraft's plugin command or file-transfer limits. Some standalone converter features, including batch workflows, are not available in the plugin.

## Validation and reporting

The v0.3.8 release reports 48 passing bundled plugin tests and successful project checks, including software-level import/edit checks. **Machine validation is separate and is not claimed by those test results.**

When reporting an issue, include the SolidCraft/plugin versions, the command used, the expected result, and a reproducible **synthetic** example where possible. Do not publish customer drawings, machine configurations, local network paths or other sensitive workshop information.

See [the v0.3.8 release notes](https://github.com/DCB-ENG/solidcraft-nc1-plugin/releases/tag/v0.3.8) for the supported cases, limitations and download checksum.
