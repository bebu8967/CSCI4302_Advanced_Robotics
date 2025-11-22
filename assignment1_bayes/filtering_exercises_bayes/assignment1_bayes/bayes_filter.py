from typing import List, Tuple

import numpy as np

from filtering_exercises_bayes.environments import GridWorld


class BayesFilter:
    """
    Bayes Filter implementation for GridWorld localization.
    Maintains and updates a belief state over all possible grid positions.
    """

    def __init__(self, env: GridWorld):
        self.env = env
        self.grid_size = env.size

        # Initialize uniform belief over all free spaces
        self.belief = np.zeros(self.grid_size)
        free_spaces = env.grid == 0
        self.belief[free_spaces] = 1.0 / np.sum(free_spaces)

        # Motion model parameters
        self.motion_noise = 0.2  # Probability of failing to execute action

        # Measurement model parameters
        self.measurement_noise = 0.5  # Probability of incorrect sensor reading
        self.measurement_tolerance = 1.0  # Distance tolerance for matching readings

    def predict(self, action: int):
        """
        TODO: Implement the Bayes Filter prediction step.

        This method should implement the prediction step of the Bayes filter by applying
        the motion model to update beliefs about the robot's position. The motion model
        should account for uncertainty in the robot's heading and possibility of failed actions.

        Implementation steps:
        1. Create a new belief array to store updated beliefs:
           - Initialize with zeros: new_belief = np.zeros_like(self.belief)
        """
        new_belief = np.zeros_like(self.belief)
        rows, columns = self.grid_size

        # print(self.grid_size, new_belief)

        """
        2. For each cell (i,j) in the grid with non-zero belief:
           - If action is forward (action == 0):
             * Consider all possible headings (right, up, left, down)
             * For each heading:
               - Calculate next position based on heading
               - If move is valid (in bounds and not obstacle):
                 * Add probability of successful move to new position
                 * Add probability of failed move to current position
             * Use self.motion_noise for probability of failed move
             * Use (1 - self.motion_noise) for probability of successful move
             * Assume uniform distribution over headings (0.25 each)
           - If action is turn (action != 0):
             * Simply copy current belief (no position change)
        """
        if action == 0:
            headings = [(0, 1), (-1, 0), (0, -1), (1, 0)] # right, up, left, down
            h_probs = 1.0 / len(headings)

            for i in range(rows):
                for j in range(columns):
                    p = self.belief[i,j]

                    # if belief is zero, skip to next cell
                    if p == 0.0:
                        continue

                    for d_i, d_j in headings:
                        new_i = d_i + i
                        new_j = d_j + j

                        valid_move = self.env._is_valid_position((new_i, new_j))

                        if valid_move:
                            # move succeeds
                            new_belief[new_i, new_j] += p * (1 - self.motion_noise) * h_probs
                            # move fails
                            new_belief[i, j] += p * self.motion_noise * h_probs
                        else: 
                            # robot stays in place
                            new_belief[i,j] += p * h_probs
        
        else: 
            new_belief = self.belief.copy()
        
        """
        3. Normalize the new belief:
           - If sum is positive, divide by sum
           - Store result in self.belief
        """
        total = new_belief.sum()
        if total > 0: 
            new_belief /= total
        self.belief = new_belief

        """
        Key variables:
        - self.belief: Current belief state (2D array)
        - self.grid_size: Size of the grid world
        - self.env.grid: Grid world map (0 for free, 1 for obstacle)
        - self.motion_noise: Probability of failing to execute action

        Parameters:
            action (int): 0 (forward), 1 (turn right), 2 (turn left)
        """

    def update(self, readings: np.ndarray):
        """
        TODO: Implement the Bayes Filter update step.

        This method should implement the update step of the Bayes filter using sensor
        readings. It should update beliefs based on how well the actual readings match
        the expected readings for each possible position and heading.

        Implementation steps:
        1. Create a likelihood array:
           - Initialize with ones: likelihood = np.ones_like(self.belief)
        """
        likelihood = np.ones_like(self.belief)
        rows, columns = self.grid_size

        """
        2. For each free cell (i,j) in the grid:
           - For each possible heading (0-3):
             * Get expected readings using self._get_expected_readings((i,j), heading)
             * Compare with actual readings:
               - For each pair of expected and actual readings:
                 * If difference < self.measurement_tolerance:
                   - Multiply by (1 - self.measurement_noise)
                 * Else:
                   - Use scaled noise: self.measurement_noise * (1.0 / (1.0 + |diff|))
             * Average likelihood over all headings (multiply by 0.25)
           - Store final likelihood in likelihood array
        """
        headings = [0,1,2,3] # right, up, left, down
        h_probs = 1.0 / len(headings)

        for i in range(rows):
            for j in range(columns):
                if not self.env._is_valid_position((i,j)):
                    likelihood[i,j] = 0.0
                    continue

                total_likelihood = 0.0

                for heading in headings:
                    expected_reading = self._get_expected_readings((i,j), heading)

                    heading_likelihood = 1.0

                    for exp_r, act_r in zip(expected_reading, readings):
                        # calculate difference
                        diff = abs(exp_r - act_r)

                        if diff < self.measurement_tolerance:
                            # Reading matches well so have a high likelihood
                            heading_likelihood *= (1.0 - self.measurement_noise)
                        else:
                            # Reading mismatches so we use noise-scaled likelihood
                            heading_likelihood *= (self.measurement_noise * (1.0 / (1.0 + diff)))

                    total_likelihood += h_probs * heading_likelihood

                likelihood[i, j] = total_likelihood
        """
        3. Update belief:
           - Multiply current belief by likelihood
           - Normalize if sum is positive
        """
        # 3. Multiply belief by likelihood
        self.belief *= likelihood

        # Normalize
        s = self.belief.sum()
        if s > 0:
            self.belief /= s
        
        """
        Key variables:
        - self.belief: Current belief state (2D array)
        - self.grid_size: Size of the grid world
        - self.env.grid: Grid world map (0 for free, 1 for obstacle)
        - self.measurement_noise: Probability of incorrect sensor reading
        - self.measurement_tolerance: Distance tolerance for matching readings

        Parameters:
            readings (np.ndarray): Array of sensor readings (distances) in each direction
        """

    def _get_expected_readings(self, pos: Tuple[int, int], heading: int) -> np.ndarray:
        """Get expected sensor readings for a given position and heading."""
        readings = np.zeros(self.env.n_beams)
        moves = [(0, 1), (-1, 0), (0, -1), (1, 0)]  # right, up, left, down

        # For each beam
        for i in range(self.env.n_beams):
            beam_dir = (heading + i) % 4
            move = moves[beam_dir]

            # Cast ray until hitting obstacle or boundary
            curr_pos = list(pos)
            distance = 0

            while True:
                curr_pos[0] += move[0]
                curr_pos[1] += move[1]
                distance += 1

                # Check if out of bounds
                if not (
                    0 <= curr_pos[0] < self.grid_size[0]
                    and 0 <= curr_pos[1] < self.grid_size[1]
                ):
                    break

                # Check if hit obstacle
                if self.env.grid[curr_pos[0], curr_pos[1]] == 1:
                    break

            readings[i] = distance

        return readings

    def get_most_likely_state(self) -> Tuple[int, int]:
        """Return the most likely state (position) based on current belief."""
        idx = np.argmax(self.belief)
        return (idx // self.grid_size[1], idx % self.grid_size[1])

    def get_belief(self) -> np.ndarray:
        """Return the current belief state."""
        return self.belief.copy()
