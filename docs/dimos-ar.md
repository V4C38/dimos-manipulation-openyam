# dimOS AR fork

This repository packages the OpenYAM bench integration. `vendor/dimos-ar/`
is a Git subtree of the ARModule repository, including the backend, clients,
and launcher. The integration imports the pinned dimOS runtime as an
installed dependency. The subtree provenance and validated revision are
recorded in `integration/ar-upstream.json`.

Keep OpenYAM bench calibration, workspace assets, and test orchestration
here. General ARModule improvements can also be made in the main ARModule
checkout. Check which change applies in both trees and validate each affected
checkout. Record shared fixes and evidence in the
[main ARModule fix tracker](MAIN_ARMODULE_FIXES.md).

Commit and push only when the user asks. Keep main ARModule and integration
commits in their respective repositories. Use
`python3 tools/ar_upstream.py status` to check the subtree and
`python3 tools/ar_upstream.py update --revision <full-sha>` from a clean
integration worktree to import a reviewed upstream revision.
