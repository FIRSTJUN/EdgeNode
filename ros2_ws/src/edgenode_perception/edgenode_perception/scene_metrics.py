"""Offline measurement evaluation; never infer ground truth from predictions."""
import math
from .person_fusion import box_iou


def detection_metrics(truth_frames,prediction_frames,iou_threshold=.5):
    if not truth_frames:
        return dict(status='UNVERIFIED_NO_LABELS',precision=None,recall=None,f1=None)
    if not 0<iou_threshold<=1:
        raise ValueError('INVALID_EVALUATION_IOU')
    tp=fp=fn=0
    cases=[]
    seen_frames=set()
    for truth in truth_frames:
        if truth.get('reviewed') is not True or truth.get('complete') is not True or not truth.get('annotation_source'):
            raise ValueError('LABELS_NOT_REVIEWED_OR_COMPLETE')
        frame_id=truth['frame_id']
        if frame_id in seen_frames:raise ValueError('DUPLICATE_LABELED_FRAME')
        seen_frames.add(frame_id)
        labels=truth['boxes'];predicted=prediction_frames.get(frame_id)
        if predicted is None:
            raise ValueError('PREDICTIONS_MISSING_FOR_LABELED_FRAME')
        for box in labels+predicted:
            a,b,c,d=box['box_xyxy']
            if not all(math.isfinite(v) for v in (a,b,c,d)) or a>=c or b>=d:
                raise ValueError('INVALID_EVALUATION_BOX')
        links={i:[j for _,j in sorted(((box_iou(p['box_xyxy'],g['box_xyxy']),j) for j,g in enumerate(labels)
                    if p['class_id']==g['class_id'] and box_iou(p['box_xyxy'],g['box_xyxy'])>=iou_threshold),reverse=True)]
               for i,p in enumerate(predicted)}
        # Maximum cardinality one-to-one matching: duplicates count as FP.
        assignments={}
        def assign(index,seen):
            for target in links[index]:
                if target in seen:continue
                seen.add(target)
                if target not in assignments or assign(assignments[target],seen):
                    assignments[target]=index
                    return True
            return False
        for index in range(len(predicted)):assign(index,set())
        matches=len(assignments);a=len(predicted)-matches;b=len(labels)-matches
        tp+=matches;fp+=a;fn+=b
        cases.append(dict(frame_id=frame_id,tp=matches,fp=a,fn=b,
                          unmatched_prediction_indices=sorted(set(range(len(predicted)))-set(assignments.values())),
                          unmatched_label_indices=sorted(set(range(len(labels)))-set(assignments))))
    return dict(status='LABELED_SUBSET_ONLY',frames=len(truth_frames),iou_threshold=iou_threshold,tp=tp,fp=fp,fn=fn,
                precision=tp/(tp+fp) if tp+fp else None,recall=tp/(tp+fn) if tp+fn else None,
                f1=2*tp/(2*tp+fp+fn) if 2*tp+fp+fn else None,cases=cases)


def range_error(predicted_m,reference):
    if (reference.get('status')!='VERIFIED' or reference.get('common_point_verified') is not True
            or reference.get('frame')!='base_link' or reference.get('range_kind')!='PLANAR_BASE_LINK_XY' or reference.get('units')!='m'
            or not reference.get('source') or not reference.get('point_definition')):
        return dict(status='UNVERIFIED_REFERENCE',absolute_error_m=None,relative_error=None)
    actual=reference['range_m']
    if not all(isinstance(v,(int,float)) and not isinstance(v,bool) and math.isfinite(v) and v>=0 for v in (predicted_m,actual)):
        raise ValueError('INVALID_RANGE_MEASUREMENT')
    error=abs(predicted_m-actual)
    return dict(status='REFERENCE_COMPARISON',predicted_m=predicted_m,reference_m=actual,
                signed_error_m=predicted_m-actual,absolute_error_m=error,
                relative_error=error/actual if actual>0 else None)
