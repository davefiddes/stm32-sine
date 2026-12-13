# Release process

This repository produces a GitHub release containing both firmware variants and
the matching source archive.

## 1. Prepare the release

1. Push all commits and verify GitHub CI Actions is successful
2. Choose a release tag using the form
   `M3_DU_vMAJOR.MINOR.PATCH`, for example `M3_DU_v5.40.0`. The project uses [semantic versioning](http://semver.org/).
3. Create the tag with `git tag -a M3_DU_v5.40.0`
4. Push the tags to the repo with `git push --tags`

## 2. Run the release workflow

1. Open **Actions** in GitHub.
2. Select **Release Firmware**.
3. Choose **Run workflow**.
4. Enter the release tag, such as `M3_DU_v5.40.0`, in the **Release tag**
   field.
5. Select the M3_DU branch and start the workflow.

## 3. Verify the draft release

Once the release workflow completes successfully, download the firmware artifacts from the
draft release and verify:

- The release contains `stm32-sine-<tag>-firmware.zip`;
- The release contains `stm32-sine-<tag>-source.tar.gz`;
- Each archive's versioned `.bin` and `.hex` filenames match the release tag;
- The archive is a valid ZIP and opens without unexpected wrapper directories;
- The source archive contains submodule contents;
- For each firmware variant (SINE and FOC):
  - Load onto supported hardware over CAN using [OpenInverter CAN Tool](https://github.com/davefiddes/openinverter-can-tool/) or equivalent
  - Verify the CAN parameters are downloaded and `version` spot value matches the release tag
  - Start the inverter in normal or manual run mode and verify basic functionality

## 4. Publish

1. Edit the draft release and replace the empty summary with concise release
   notes using the template below
2. If this is a normal release, unset **This is a pre-release**.
3. Publish the release.

## Release Notes Template

The following template should be used for the release notes:

```text
## What's New

* Feature 1
* Feature 2
* Fixed bug #<issue number>

## Hardware Support

* Rear Drive Unit(RDU) - Ready for vehicle integration and bench testing
* Front Drive Unit(FDU) - Supported in firmware but still under development

**Full Changelog**: https://github.com/davefiddes/stm32-sine/compare/M3_DU_v5.39.0...M3_DU_v5.40.0
```
