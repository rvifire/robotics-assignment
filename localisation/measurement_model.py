'''
Likelihood Field Measurement Model

Likelihood field range finder model
'''
import math

import numpy as np
from scipy.ndimage import distance_transform_edt


class MeasurementModel:

    def __init__(self, resolution, width, height, origin_pos_x, origin_pos_y, data, params):
        '''
        Build the likelihood field for one occupancy grid map

        Parameters:
        resolution : float
            The map resolution [m/cell]
        width : int
            Map width [cells]
        height : int
            Map height [cells]
        origin_pos_x, origin_pos_y : float
            The origin of the map [m, m, rad]
            The real-world pose of the cell (0,0) in the map
        data : list
            The map data in row-major order starting with (0,0)
        params : tuple (sigma_hit, z_hit, z_rand, z_max)
            sigma_hit : standard deviation of Gaussian
            z_hit : Weight of Gaussian term
            z_rand : Weight of random measurement term
            z_max : Maximum range of beam
        '''

        # The map resolution [m/cell]
        self.resolution = resolution
        # Map width [cells]
        self.width = width
        # Map height [cells]
        self.height = height
        # The origin of the map [m, m, rad]
        # This is the real-world pose of the cell (0,0) in the map
        self.origin_x = origin_pos_x
        self.origin_y = origin_pos_y

        # Likelihood field parameters
        self.sigma_hit, self.z_hit, self.z_rand, self.z_max = params


        # The map data in row-major order starting with (0,0)
        # Occupancy probabilities are in the range [0,100] Unknown is -1
        raw = np.asarray(data, dtype=np.int8)

        self.grid = raw.reshape(self.height, self.width)

        self.free_rows, self.free_cols = np.nonzero(self.grid == 0)

        # Reformat grid for edt
        edt_input = np.where(self.grid == 100, 0, 1)

        # Use euclidian distance transform to find euclid dist (d) between each cell and its nearest wall
        self.d_grid = distance_transform_edt(edt_input, sampling=self.resolution)

        # Compute likelihood for all cells
        self.like_field = (self.z_hit * 1 / math.sqrt(2*math.pi*self.sigma_hit**2) * np.exp(-self.d_grid**2 / (2*self.sigma_hit**2)) + self.z_rand / self.z_max)

        # Set unexplored cells to flat likelihood 1/z_max
        self.like_field = np.where(
            self.grid == -1,
            1.0 / self.z_max,
            self.like_field
        )



    def endpoint_lookup(self, x_pos, y_pos):
        '''
        Lookup likelihood for every beam endpoint in the likelihood field

        Parameters:
        x_pos : ndarray (N,K)
            x coordinate of each beam endpoint
        y_pos : ndarray (N,K)
            y coordinate of each beam endpoint
        '''
        # Coordinates start from corner of a cell
        # Use floor to prevent small negative values landing inside map
        # Points in upper half of cell would point to next cell if rounded
        row = np.floor((y_pos-self.origin_y) / self.resolution).astype(int)
        col = np.floor((x_pos-self.origin_x) / self.resolution).astype(int)

        # Beams which end outside the map get 1/z_max, same as occluded regions
        vals = np.empty(x_pos.shape)
        vals.fill(1 / self.z_max)

        # Bottom of map is row index 0
        inside = (row >= 0) & (row < self.height) & (col >= 0) & (col < self.width)
        vals[inside] = self.like_field[row[inside], col[inside]]

        return vals


    def sample_free_poses(self, k, rng):
        idx = rng.integers(0, len(self.free_rows), k)
        # uses rng to randomise the particles position relactive to a cell (Such that multiple particles choosing the same cell arent in the exact same position)

        x = self.origin_x + (self.free_cols[idx] + rng.random(k)) * self.resolution
        y = self.origin_y + (self.free_rows[idx] + rng.random(k)) * self.resolution
        th = rng.uniform(-np.pi, np.pi, k)
        return np.column_stack((x, y, th))


    def calculate_endpoints(self, particles, ranges, angles, x_sens_off, y_sens_off):
        '''
        Compute the beam endpoints for all beams for all particles

        Parameters:
        particles : ndarray (N,3) float
            One row per particle [x, y, theta]
        ranges : ndarray (K) float
            Range of each beam
        angles : ndarray (K) float
            Angle of each beam relative to robot heading
        x_sens_off : float
            Sensor offset in x axis relative to robot center
        y_sens_off : float
            Sensor offset in y axis relative to robot center
        
        '''

        x = particles[:, 0].reshape(-1, 1)
        y = particles[:, 1].reshape(-1, 1)
        theta = particles[:, 2].reshape(-1, 1)
        
        x_end = x + x_sens_off * np.cos(theta) - y_sens_off * np.sin(theta) + ranges * np.cos(theta + angles)
        y_end = y + y_sens_off * np.cos(theta) + x_sens_off * np.sin(theta) + ranges * np.sin(theta + angles)

        return x_end, y_end
        
        

