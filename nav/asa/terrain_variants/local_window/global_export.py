"""在独立工作进程导出历史全局导航图，不让重计算阻塞实时 ROS 回调。

Global historical graph export in a process isolated from real-time ROS I/O.
"""
import json
import os


def lower_priority():
    """降低导出工作进程的调度优先级。"""
    os.nice(5)
    # Keep historical graph validation from competing with the three real-time
    # classifier threads and the LiDAR/mapper processes.
    os.environ['OMP_NUM_THREADS']='1'
    import ctypes
    omp=ctypes.CDLL('libgomp.so.1')
    omp.omp_set_num_threads.argtypes=[ctypes.c_int]
    omp.omp_set_num_threads(1)


def export_document(config, results, generation, revision, metadata, pose_graph_context=None):
    """将已完成的分块及元数据组装成历史导航图文档。"""
    from paper_pipeline import Engine
    from replay_paper import json_safe
    # snapshot only consumes the completed results and configuration. Never
    # pickle/copy native BVH pointers or initialize a ROS node in this worker.
    view=Engine.__new__(Engine)
    view.config=config;view.results=results;view.pending=set()
    view.generation=generation;view.revision=revision
    view.pose_graph_context=pose_graph_context
    document=json_safe(view.snapshot(rebuild_polygons=True))
    document.update(metadata)
    return json.dumps(document,separators=(',',':'),allow_nan=False)
