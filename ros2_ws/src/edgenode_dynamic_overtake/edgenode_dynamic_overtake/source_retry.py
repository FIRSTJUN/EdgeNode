"""Revisit a deferred source budget promptly; never retry inside its callback.

The unchanged validation callback still owns all clocks and permission. There
is no path/speed publication or validation bypass in this timer adapter.
"""
import time


def run_with_source_retry(timer,nominal_s,retry_s,callback,waiting):
    started=time.monotonic_ns();timer.cancel()
    try:return callback()
    finally:
        elapsed=(time.monotonic_ns()-started)/1e9
        period=max(.02,min(retry_s,nominal_s))if waiting()else max(.02,nominal_s-elapsed)
        timer.timer_period_ns=round(period*1e9);timer.reset()
