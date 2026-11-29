# cu-asset-cache

Copper's host simulations and inference tasks use `ensure_asset` during setup.
It reuses a local asset or downloads it to a temporary file beside the destination.
The completed file becomes visible after validation. Existing Copper download
caches can supply the file offline.
