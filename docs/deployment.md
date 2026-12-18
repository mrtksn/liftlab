# Deployment

LiftLab is a static site at https://liftlab.fly/app, and for now also at https://mrtksn.github.io/liftlab/. Both serve the `main` branch from the repository root, with no build step, and both follow a push to `main` by themselves: liftlab.fly's server looks for a new commit every minute, GitHub Pages runs its own deployment. Changes in a local working folder reach neither until they are committed and pushed.

A browser keeps LiftLab's drones, designs and worlds by address. *Airframe → Import / export → Everything in this browser* copies them from the GitHub address to liftlab.fly/app (`js/move-data.js`, `move.html`) or saves them to a file. `defaults/site.json` names the addresses (`url`, `oldUrls`) and the pages the bridge on a person's computer lets in (`bridge.origins`).

## Publishing site changes

After editing the LiftLab HTML, JavaScript or CSS, run `python3 tools/stamp_ui_assets.py` before committing. It updates the versioned assets and the build ID shown in the LiftLab header, the Console and the FC lab. The ID is a short hash of the pages and their versioned assets. CI checks it with `python3 tools/stamp_ui_assets.py --check`. The shared UI needs no framework build step. [UI design guide](ui-design-system.md)

1. Review `git status` and `git diff`. Stage the intended files explicitly; leave unrelated work and firmware exports out.
2. Commit and push the reviewed changes to `origin main`.
3. In GitHub → Actions, check **pages build and deployment** for the pushed commit. The history contains individual runs, not a separate workflow for every change.
4. Once the deployment succeeds, reload the site. If it still shows old controls, try a hard reload or a private window and confirm the run deployed the intended commit.

For a manual retry, open the Pages run for the intended commit and use **Re-run all jobs**. This redeploys that run's revision; it cannot publish local changes that have not been pushed. Avoid using an older run to verify newer work.

## Firmware is a separate release

**Board firmware and host programs** validates chip/host builds and selected tests, and uploads the built firmware bundles as an artifact. It does not publish a website or replace the checked-in firmware bundles. A successful Pages run does not imply that board checks passed, and neither proves real-flight behavior.

After native firmware changes, the bundles in `firmware/` must be rebuilt and committed; Pages serves those files and does not compile firmware on demand. Two ways:

- **From CI (no local ESP-IDF):** every run of **Board firmware and host programs** builds the six chip/role bundles with `tools/build_firmware.sh` in the ESP-IDF 5.3.2 container and uploads them with their manifest as the artifact `firmware-COMMIT` (30 days). Download it (`gh run download RUN -n firmware-COMMIT -D firmware`), review `git diff --stat firmware`, and commit the bundles and manifest.
- **Locally:** activate ESP-IDF 5.3.2 and run `sh tools/build_firmware.sh`. It stamps every build with this checkout's commit (`+changes` when `runner/` has uncommitted edits); `ONLY=esp32s3-flight` builds one bundle.

Each build reports that stamp to `version` and at power-on, and the manifest records it: the install dialog compares the two when it connects. `sh tools/check_firmware_fresh.sh` says whether the checked-in bundles were built from the current firmware source (exit 1 lists the commits since); CI runs it and leaves a warning when they are stale. For browser C/WebAssembly changes, regenerate the corresponding checked-in artifacts with `runner/fc/build_wasm.sh` or `runner/build_wasm.sh` and validate them separately.

Custom sensor C saved in a design needs a matching rebuilt firmware installation. Saving a design or deploying the website does not compile its driver source. See [hardware wiring](hardware-wiring.md) and [board support](boards.md).
