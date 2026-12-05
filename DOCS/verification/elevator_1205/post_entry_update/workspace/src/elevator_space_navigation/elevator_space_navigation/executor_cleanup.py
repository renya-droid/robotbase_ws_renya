"""Drain workers before destroying ROS entities, including the installed Jazzy API."""
from concurrent.futures import ThreadPoolExecutor
import inspect


def shutdown_executor(executor):
    # Newer rclpy exposes the worker join as a public argument. The installed
    # build has only Executor.shutdown(timeout_sec), which does not join its pool.
    if 'wait_for_threads' in inspect.signature(executor.shutdown).parameters:
        executor.shutdown(wait_for_threads=True)
    else:
        pool = getattr(executor, '_executor', None)
        if isinstance(pool, ThreadPoolExecutor):
            # The caller has stopped spinning. Join BEFORE the old shutdown
            # destroys guards that in-flight take/handler code may still use.
            pool.shutdown(wait=True)
        seen=set()
        for _ in range(16):
            tasks=set(getattr(executor, '_futures', ()))
            tasks.update(getattr(executor, '_pending_tasks', {}))
            tasks.update(getattr(executor, '_ready_tasks', ()))
            pending=tasks-seen
            if not pending:break
            for task in pending:
                if not task.done():task.cancel()
                if task.done() and not task.cancelled():task.result()
            seen.update(pending)
        else:
            raise RuntimeError('executor callback cleanup did not settle')
        executor.shutdown()
