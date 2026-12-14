"""管理 RViz 的局部通行格显示缓存。旧几何可保留作历史，但不等同于当前可通行。

Latest completed cells per slab for RViz, separate from current validity.

A replacement owns the entire slab, including deletion. New dirty input keeps
the preceding geometry as history; it cannot certify current traversability.
"""

from angular_display import row_style


class LocalDisplay:
    def __init__(self):
        """初始化分块显示状态和历史记录。"""
        self.clear()

    def clear(self):
        """移除显示缓存中的历史和当前分块。"""
        self.cells = {}
        self.dirty = set()
        self.archive_cells = {}
        self.old_config = set()

    def archive(self):
        """把当前显示结果转存为历史快照。"""
        for key, rows in self.cells.items():
            self.archive_cells[key] = list(rows)
        self.cells.clear()
        self.dirty.clear()
        self.old_config.clear()

    def parameters_changed(self):
        """把旧参数下计算的结果标为历史，等待新的分类结果覆盖。"""
        self.old_config.update(self.cells)

    def invalidate(self, keys):
        """标记受新网格影响的分块，保留旧结果供显示。"""
        self.dirty.update(keys)

    def replace(self, slabs):
        """用已完成的结果整块替换旧显示记录，空块也会生效。"""
        for slab in slabs:
            key = tuple(slab['key'])
            # Rejected rows erase previously permitted cells, without adding
            # thousands of points to the visualization workload.
            cells = [tuple(row) for row in slab['cells'] if row[3]]
            # No surviving Mesh surfaces: retain the preceding result as
            # historical evidence, never as current green. A populated slab
            # (even all-rejected) authoritatively replaces its older evidence.
            if not slab['cells']:
                previous = self.cells.get(key)
                if previous:
                    self.archive_cells[key] = list(previous)
            else:
                self.archive_cells.pop(key, None)
            if cells:
                self.cells[key] = cells
            else:
                self.cells.pop(key, None)
            self.dirty.discard(key)
            self.old_config.discard(key)

    def snapshot(self, yaw_bins, stale=False):
        """按有效性和朝向生成用于发布的完整显示快照。"""
        full = (1 << yaw_bins)-1
        green, amber, current_green, current_amber, historical, archived = [], [], [], [], [], []
        for rows in self.archive_cells.values():
            archived.extend(row[:3] for row in rows)
        for key, rows in self.cells.items():
            for row in rows:
                xyz = row[:3]
                comfortable,freedom=row_style(row,yaw_bins)
                colored=xyz if comfortable else (*xyz,freedom)
                if key in self.old_config:
                    archived.append(xyz)
                    continue
                else:
                    (green if comfortable else amber).append(colored)
                if stale or key in self.dirty or key in self.old_config:
                    historical.append(xyz)
                else:
                    (current_green if comfortable else current_amber).append(colored)
        return dict(green=green, amber=amber, current_green=current_green,
                    current_amber=current_amber, historical=historical, archived=archived)

    def to_document(self, frame, session, config):
        """把缓存序列化为含坐标系、会话和参数的文档。"""
        return dict(schema=2, cell_fields=['ix','iy','iz','yaw_mask','comfortable_mask','feasible_yaw_radians'],
                    frame=frame, map_session=session, config=config,
                    slabs=[dict(key=list(k), cells=rows) for k,rows in self.cells.items()],
                    archived=[dict(key=list(k), cells=rows) for k,rows in self.archive_cells.items()])

    def load_document(self, document, frame, session):
        """校验坐标系和会话后恢复已保存的显示缓存。"""
        if not session or document.get('map_session')!=session or document.get('frame')!=frame:
            return False
        for slab in document.get('archived',[])+document.get('slabs',[]):
            self.archive_cells[tuple(slab['key'])]=[tuple(row) for row in slab['cells']]
        return True
