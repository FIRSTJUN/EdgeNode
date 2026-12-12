"""이미 DDS에 도착한 원시 Ego만 한정된 개수로 전달한다."""

BASIS='ORIGINAL_EGO_POSITION_QUEUE_DRAIN_V1'
DEPTH=64


def drain_original_ego(subscription,callback,*,limit=DEPTH):
    if type(limit)is not int or not 1<=limit<=DEPTH:
        raise ValueError('D_EGO_ORIGINAL_DRAIN_LIMIT_INVALID')
    count=0
    for _ in range(limit):
        with subscription.handle:
            taken=subscription.handle.take_message(subscription.msg_type,subscription.raw)
        if taken is None:
            break
        callback(taken[0])
        count+=1
    return count
