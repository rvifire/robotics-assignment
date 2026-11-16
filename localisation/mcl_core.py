'''
Monte Carlo Localisation Core
'''
import numpy as np
import math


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
    def init_uniform_particles(self):
        raise NotImplementedError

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

