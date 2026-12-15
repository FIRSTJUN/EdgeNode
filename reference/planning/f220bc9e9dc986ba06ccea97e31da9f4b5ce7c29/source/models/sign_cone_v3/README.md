# YOLO26n Sign & Cone Detection v3

## Detection Classes

0: sign_30
1: sign_50
2: traffic_cone

## Model

- YOLO26n
- Ultralytics 8.4.208
- Trained with edgenode_sign_cone_v3_full_labels

## Evaluation

Test images: 50
Test objects: 54

Precision: 0.748
Recall: 0.971
mAP50: 0.897
mAP50-95: 0.681

## Current Status

- MORAI real-time detection tested.
- Improved sign detection compared with v1 and v2.
- Occasional sign_30 -> sign_50 misclassification remains.
- Traffic cone detection tested.
- NOT validated for automatic speed control.

## Topics

Input: /camera/image/compressed
Debug: /perception/sign_only/debug

## Notes

Experimental perception model.
Previous versions are retained for comparison.
