# YOLO26n Sign & Cone Detection v3

Imported selectively from `origin/planning` for the independent construction
recognition node. Classes are `sign_30`, `sign_50`, and `traffic_cone`.

The model is experimental: its source report records precision 0.748, recall
0.971, mAP50 0.897, and occasional `sign_30`/`sign_50` confusion. Runtime
integration therefore rejects overlapping class conflicts and requires two
distinct `sign_30` frames before applying the construction speed cap.

The current MORAI source was observed read-only as `Camera-4`, 1280x960 JPEG.
The node preserves that frame ID and uses the imported 640x480 native ROI
without republishing or re-encoding the camera stream.
