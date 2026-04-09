import numpy as np
import viro_rbpf_slam.rbpf_slam_utils as utils

class Tile:
    def __init__(self, size=32):
        self.size = size
        # We'll use a dictionary for sparsity within the tile, 
        # or a numpy array if it gets very dense. 
        # For now, dictionary is more consistent with existing RBPF style.
        self.data = {} 
        self.ref_count = 1 # Used for CoW logic

class GridMap:
    def __init__(self, map_param, gsize=0.1, tile_size=32):
        self.map_param = map_param # [lo_occ, lo_free, lo_max, lo_min]
        self.gsize = gsize
        self.tile_size = tile_size
        self.tiles = {} # { (tx, ty): TileObject }
        self.boundary = [9999, -9999, 9999, -9999]

    def __deepcopy__(self, memo):
        # CUSTOM DEEPCOPY: Copy the dictionary of tile references and increment ref counts.
        # This is O(T) where T is number of tiles, instead of O(N) where N is number of cells.
        new_map = GridMap(self.map_param, self.gsize, self.tile_size)
        new_map.boundary = list(self.boundary)
        for t_coord, tile in self.tiles.items():
            tile.ref_count += 1
            new_map.tiles[t_coord] = tile
        return new_map

    def GetGridProb(self, pos):
        tx, ty = pos[0] // self.tile_size, pos[1] // self.tile_size
        lx, ly = pos[0] % self.tile_size, pos[1] % self.tile_size
        
        if (tx, ty) in self.tiles:
            tile_data = self.tiles[(tx, ty)].data
            if (lx, ly) in tile_data:
                val = tile_data[(lx, ly)]
                return np.exp(val) / (1.0 + np.exp(val))
        return 0.5

    def GetCoordProb(self, pos_m):
        gx, gy = int(round(pos_m[0]/self.gsize)), int(round(pos_m[1]/self.gsize))
        return self.GetGridProb((gx, gy))

    def _get_tile_for_write(self, tx, ty):
        """
        CoW (Copy-on-Write) logic: if tile is shared, clone it before writing.
        """
        if (tx, ty) not in self.tiles:
            self.tiles[(tx, ty)] = Tile(self.tile_size)
            return self.tiles[(tx, ty)]
        
        tile = self.tiles[(tx, ty)]
        if tile.ref_count > 1:
            # Clone tile
            new_tile = Tile(self.tile_size)
            new_tile.data = dict(tile.data)
            tile.ref_count -= 1
            self.tiles[(tx, ty)] = new_tile
            return new_tile
        return tile

    def GridMapLine(self, x0_m, x1_m, y0_m, y1_m):
        x0, x1 = int(round(x0_m/self.gsize)), int(round(x1_m/self.gsize))
        y0, y1 = int(round(y0_m/self.gsize)), int(round(y1_m/self.gsize))

        rec = utils.Bresenham(x0, x1, y0, y1)
        if not rec: return

        for i in range(len(rec)):
            change = self.map_param[0] if i == len(rec)-1 else self.map_param[1]
            p = rec[i]
            
            tx, ty = p[0] // self.tile_size, p[1] // self.tile_size
            lx, ly = p[0] % self.tile_size, p[1] % self.tile_size
            
            tile = self._get_tile_for_write(tx, ty)
            if (lx, ly) in tile.data:
                tile.data[(lx, ly)] += change
            else:
                tile.data[(lx, ly)] = change
                # Update boundaries
                if p[0] < self.boundary[0]: self.boundary[0] = p[0]
                if p[0] > self.boundary[1]: self.boundary[1] = p[0]
                if p[1] < self.boundary[2]: self.boundary[2] = p[1]
                if p[1] > self.boundary[3]: self.boundary[3] = p[1]

            # Clamp Log-Odds
            if tile.data[(lx, ly)] > self.map_param[2]: tile.data[(lx, ly)] = self.map_param[2]
            if tile.data[(lx, ly)] < self.map_param[3]: tile.data[(lx, ly)] = self.map_param[3]

    def GetOccupiedPointCloud(self, center_m=None, radius_m=5.0, threshold=0.7):
        points = []
        if center_m is not None:
            gx0, gy0 = int(round(center_m[0]/self.gsize)), int(round(center_m[1]/self.gsize))
            grad = int(round(radius_m/self.gsize))
            for i in range(gx0 - grad, gx0 + grad):
                for j in range(gy0 - grad, gy0 + grad):
                    p = (i, j)
                    if self.GetGridProb(p) > threshold:
                        points.append([i * self.gsize, j * self.gsize])
        else:
            for (tx, ty), tile in self.tiles.items():
                for (lx, ly), val in tile.data.items():
                    if np.exp(val) / (1.0 + np.exp(val)) > threshold:
                        gx, gy = tx * self.tile_size + lx, ty * self.tile_size + ly
                        points.append([gx * self.gsize, gy * self.gsize])
        
        return np.array(points) if points else np.empty((0, 2))
