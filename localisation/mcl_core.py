'''
Monte Carlo Localisation Core

Particle Filter for localisation
'''
import math

import numpy as np

def logaddexp(loga, logb):
    max_log = max(loga, logb)

    return max_log + np.log(np.exp(loga - max_log) + np.exp(logb - max_log))

def normalise_angle(angle):
    '''
    Normalise an angle (or array of angles) in between -pi and pi

    Parameters:
    angle : float or ndarray
    '''
    return np.arctan2(np.sin(angle), np.cos(angle))

class ParticleFilter:

    def __init__(self, n_particles, seed, alphas):
        '''
        Create an empty particle filter

        Parameters:

        n_particles : int
            Number of particles
        seed : int
            Random seed allows for values to be reproduced
        alphas : tuple (alpha1, alpha2, alpha3, alpha4)
            Tuple of four floats which are used as the motion model noise parameteres
        '''
        
        self.n_particles = n_particles
        self.seed = seed
        self.rand = np.random.default_rng(self.seed)
        self.alphas = alphas
        self.particles = None
        self.weights = None
        self.w_slow = 0.0
        self.w_fast = 0.0


    def predict(self, odom_prev, odom_now):
        '''
        Propagate each particles according to robots motion model
        All particles recieve the same uncertain motion command

        Motion model implemented is sample_motion_model_odometry algorithm as detailed in Probabilistic Robotics
        
        Parameters:

        odom_prev : tuple (x, y, theta)
            Odometry pose at previous update
        odom_now : tuple (x, y, theta)
            Odometry pose at current update

        '''

        x_prev, y_prev, th_prev = odom_prev
        x_now, y_now, th_now = odom_now

        delta_x = x_now - x_prev
        delta_y = y_now - y_prev

        delta_trans = math.hypot(delta_x, delta_y)

        if delta_trans < 0.00001:
            delta_rot1 = 0.0
        else:
            delta_rot1 = normalise_angle(math.atan2(delta_y,delta_x) - th_prev)

        delta_rot2 = normalise_angle(th_now - th_prev - delta_rot1)

        # Add Gaussian Noise

        # Treat forward and backward motion symmetrically
        sym_rot1 = min(abs(delta_rot1),
                               abs(normalise_angle(delta_rot1 - math.pi)))
        sym_rot2 = min(abs(delta_rot2),
                               abs(normalise_angle(delta_rot2 - math.pi)))

        a1, a2, a3, a4 = self.alphas

        # Generate noise samples per particle
        rot1_vals = delta_rot1 - self.rand.normal(0.0, math.sqrt(a1 * sym_rot1**2
                                                    + a2 * delta_trans**2), self.n_particles)

        trans_vals = delta_trans - self.rand.normal(0.0, math.sqrt(a3 * delta_trans**2
                                                    + a4 * sym_rot1**2
                                                    + a4 * sym_rot2**2), self.n_particles)

        rot2_vals = delta_rot2 - self.rand.normal(0.0, math.sqrt(a1 * sym_rot2**2
                                                    + a2 * delta_trans**2), self.n_particles)

        # Apply noisy motion to every particle
        th_vals = self.particles[:, 2]
        self.particles[:, 0] += trans_vals * np.cos(th_vals + rot1_vals)
        self.particles[:, 1] += trans_vals * np.sin(th_vals + rot1_vals)
        self.particles[:, 2] = normalise_angle(th_vals + rot1_vals + rot2_vals)


    # Initial particles are generated uniformly spread over the known map
    def init_uniform_particles(self, mm):

        # Returns 2d ndarray of row,col indicies of unoccupied cells
        free_indicies = np.argwhere(mm.grid == 0)

        if len(free_indicies) == 0: return

        self.particles = np.zeros((self.n_particles, 3))

        choices = self.rand.choice(free_indicies, self.n_particles)

        self.particles[:, 0] = mm.origin_x + choices[:, 1] * mm.resolution
        self.particles[:, 1] = mm.origin_y + choices[:, 0] * mm.resolution
        self.particles[:, 2] = self.rand.uniform(-(np.pi), np.pi, self.n_particles)

        # Weight values
        self.weights = np.empty(shape=self.n_particles)
        self.weights.fill(1/self.n_particles)

    # Initial particles are generated concentrated around a know start position
    def init_concentrated_particles(self, x_init, y_init, theta_init, sigma_xy, sigma_theta):
        '''
        Initialise particles as a cloud, concentrated around a known start pose.

        Parameters:
        x_init, y_init : float
            Known start position in the map
        theta_init : float
            Known start heading in radians
        sigma_xy : float
            Standard deviation of position spread
        sigma_theta : float
            Standard deviation of heading spread
        '''
        self.particles = np.zeros((self.n_particles, 3))
        
        # X values
        self.particles[:, 0] = self.rand.normal(x_init, sigma_xy, self.n_particles)
        # Y values
        self.particles[:, 1] = self.rand.normal(y_init, sigma_xy, self.n_particles)
        # Theta values
        self.particles[:, 2] = self.rand.normal(theta_init, sigma_theta, self.n_particles)
        # Weight values
        self.weights = np.empty(shape=self.n_particles)
        self.weights.fill(1/self.n_particles)

    def update_weights(self, mm, angle_min, angle_increment, range_min, range_max, ranges, x_sens_off, y_sens_off):
        '''
        Weight every particle based on the fitness of the given laser scan at its given pose

        Parameters:
        mm : MeasurementModel
            Measurement model build from recent map
        angle_min : float
            Angle of first beam relative to heading
        angle_increment : float
            Angle between consecutive beams
        range_min : float
            Minimum beam range
        range_max : float
            Maximum beam range
        ranges : ndarray 
            Range of every beam in the scan
        x_sens_off : float
            Sensor offset in x axis relative to robot center
        y_sens_off : float
            Sensor offset in y axis relative to robot center
        '''

        # Build array of angles for each beam        
        angles = angle_min + (np.arange(len(ranges)) * angle_increment)

        ranges = np.asarray(ranges)

        valid = (ranges >= range_min) & (ranges <= range_max)

        # Discard beams which are not valid
        angles = angles[valid]
        ranges = ranges[valid]

        # Subsample beams using all 360 makes weights overconfident for a few particles
        MAX_BEAMS = 60
        if len(ranges) > MAX_BEAMS:
            # Too many beams keep every step-th one
            step = len(ranges) // MAX_BEAMS
            angles, ranges = angles[::step], ranges[::step]

        # Calculate endpoints and lookup likelihood grid
        x_end, y_end = mm.calculate_endpoints(self.particles, ranges, angles, x_sens_off, y_sens_off)

        p = mm.endpoint_lookup(x_end, y_end)

        # Summed log likelihood for each particle
        log_p = np.log(p)
        log_q = np.sum(log_p, axis=1)

        # Find max log-likelihood
        max_q = np.max(log_q)

        lse_q = max_q + np.log(np.sum(np.exp(log_q - max_q)))

        #take average of all particles as a measure of how well they estimate the robot
        # w_avg = np.mean(q)
        log_w_avg = lse_q - np.log(self.n_particles)

        if self.w_slow == 0.0:
            self.w_slow = log_w_avg
            self.w_fast = log_w_avg
        else:
            # self.w_slow += 0.001 * (w_avg - self.w_slow)
            # w_slow = 0.999 * w_slow + 0.001 * w_avg
            self.w_slow = logaddexp(np.log(0.999) + self.w_slow, np.log(0.001) + log_w_avg)

            # self.w_fast += 0.1 * (w_avg - self.w_fast)
            # w_fast = 0.9 * w_fast + 0.1 * w_avg
            self.w_fast = logaddexp(np.log(0.9) + self.w_fast, np.log(0.1) + log_w_avg)

        self.weights = np.exp(log_q - lse_q)
        # Normalise weights
        self.weights = self.weights/ np.sum(self.weights)


    def resample(self,mm):
        '''
        Resample particles with replacement according to weights
        '''
        
        # replace=True handles bootstrap sampling with replacement
        self.particles = self.rand.choice(a=self.particles, size=self.n_particles, replace= True, p=self.weights, shuffle=False)

        if self.w_slow != 0.0:
            # ratio = self.w_fast / self.w_slow
            ratio = np.exp(self.w_fast - self.w_slow)
            p_inject = 0.05 * max(0.0, 1.0 - ratio / 0.5)
            replace = self.rand.random(self.n_particles) < p_inject
            k = int(replace.sum())
            if k and len(mm.free_rows):
                self.particles[replace] = mm.sample_free_poses(k, self.rand)

        # Reset weights
        self.weights = np.empty(shape=self.n_particles)
        self.weights.fill(1/self.n_particles)

    def estimate_pose(self):
        '''
        Compute estimated pose as weighted sum of all particle positions and headings
        '''
        x = self.particles[:, 0]
        y = self.particles[:, 1] 
        theta = self.particles[:, 2]
        x_pos = np.sum(x*self.weights)
        y_pos = np.sum(y*self.weights)
        heading = np.arctan2(np.sum(np.sin(theta)*self.weights), np.sum(np.cos(theta)*self.weights))

        return (x_pos,y_pos,heading)
    