def init_fuzzy_controllers(self):
    
    # ── Antecedent 1: Obstacle Distance ──────────────────────────────
    obstacle_distance = ctrl.Antecedent(np.arange(0, 4.01, 0.01), 'Obstacle_Distance')
    obstacle_distance['Very_Near'] = fuzz.trapmf(obstacle_distance.universe, [-0.9, 0,   0,   0.9])
    obstacle_distance['Near']      = fuzz.trimf(obstacle_distance.universe,  [0,   1.0,  2.0])
    obstacle_distance['Midway']    = fuzz.trimf(obstacle_distance.universe,  [1.0, 2.0,  3.0])
    obstacle_distance['Far']       = fuzz.trimf(obstacle_distance.universe,  [2.0, 3.0,  4.0])
    obstacle_distance['Very_Far']  = fuzz.trapmf(obstacle_distance.universe, [3.1, 4.0, 4.0, 4.9])

    # ── Antecedent 2: Angular Input (sector 1–90, 45 = straight) ─────
    angular_input = ctrl.Antecedent(np.arange(0, 90.01, 0.1), 'Angular_Input')
    angular_input['very_left']  = fuzz.trapmf(angular_input.universe, [-20.25, -2.25, 0,    22.5])
    angular_input['left']       = fuzz.trimf(angular_input.universe,  [0,      22.5,  45.0])
    angular_input['zero']       = fuzz.trimf(angular_input.universe,  [22.5,   45.0,  67.5])
    angular_input['right']      = fuzz.trimf(angular_input.universe,  [45.0,   67.5,  90.0])
    angular_input['very_right'] = fuzz.trapmf(angular_input.universe, [67.5,   90.0,  90.0, 110.2])

    # ── Consequent 1: Linear Velocity ─────────────────────────────────
    if self.environment_mode == 'static':
        lin_vel_max = 0.7
    else:
        lin_vel_max = 1.8
        s = lin_vel_max

    linear_velocity = ctrl.Consequent(np.arange(0, s + 0.01, 0.01), 'Linear_Velocity')
    linear_velocity['Very_Low']  = fuzz.trimf(linear_velocity.universe, [0,        0,        s * 0.25])
    linear_velocity['Low']       = fuzz.trimf(linear_velocity.universe, [0,        s * 0.25, s * 0.50])
    linear_velocity['Medium']    = fuzz.trimf(linear_velocity.universe, [s * 0.25, s * 0.50, s * 0.75])
    linear_velocity['High']      = fuzz.trimf(linear_velocity.universe, [s * 0.50, s * 0.75, s])
    linear_velocity['Very_High'] = fuzz.trimf(linear_velocity.universe, [s * 0.75, s,        s])

    # ── Consequent 2: Angular Velocity ────────────────────────────────
    if self.environment_mode == 'static':
        ang_max = np.pi
        angular_output = ctrl.Consequent(np.arange(-ang_max, ang_max + 0.01, 0.01), 'Angular_Output')
    else:
        ang_max = 3.5
        angular_output = ctrl.Consequent(np.arange(-ang_max, ang_max + 0.01, 0.01), 'Angular_Output')

    a = ang_max
    angular_output['very_neg'] = fuzz.trapmf(angular_output.universe, [-a,       -a,       -a,       -a * 0.5])
    angular_output['neg']      = fuzz.trimf(angular_output.universe,  [-a,       -a * 0.5,  0])
    angular_output['zero']     = fuzz.trimf(angular_output.universe,  [-a * 0.5,  0,         a * 0.5])
    angular_output['pos']      = fuzz.trimf(angular_output.universe,  [0,         a * 0.5,   a])
    angular_output['very_pos'] = fuzz.trapmf(angular_output.universe, [a * 0.5,   a,         a,        a])

    # ── MISO Rules ────────────────────────────────────────────────────
    # Layout:
    #   Rows    → obstacle distance (Very_Near → Very_Far)
    #   Columns → angular input     (very_left, left, zero, right, very_right)
    #
    # Linear velocity logic:
    #   - Near obstacle → slow down regardless of heading
    #   - Aligned (zero) + far → speed up
    #   - Turning sharply → reduce speed
    #
    # Angular velocity logic:
    #   - Direction (left/right) always determines sign of angular output
    #   - Near obstacle + sharp turn → spin faster to escape
    #   - Far obstacle + small turn  → gentle correction

    rules = [

        # ── Very_Near: stop and spin fast to escape ──────────────────
        ctrl.Rule(obstacle_distance['Very_Near'] & angular_input['very_left'],  
                  (linear_velocity['Very_Low'],  angular_output['very_pos'])),
        ctrl.Rule(obstacle_distance['Very_Near'] & angular_input['left'],       
                  (linear_velocity['Very_Low'],  angular_output['very_pos'])),
        ctrl.Rule(obstacle_distance['Very_Near'] & angular_input['zero'],       
                  (linear_velocity['Very_Low'],  angular_output['zero'])),
        ctrl.Rule(obstacle_distance['Very_Near'] & angular_input['right'],      
                  (linear_velocity['Very_Low'],  angular_output['very_neg'])),
        ctrl.Rule(obstacle_distance['Very_Near'] & angular_input['very_right'], 
                  (linear_velocity['Very_Low'],  angular_output['very_neg'])),

        # ── Near: slow and turn actively ─────────────────────────────
        ctrl.Rule(obstacle_distance['Near'] & angular_input['very_left'],  
                  (linear_velocity['Very_Low'],  angular_output['very_pos'])),
        ctrl.Rule(obstacle_distance['Near'] & angular_input['left'],       
                  (linear_velocity['Very_Low'],  angular_output['pos'])),
        ctrl.Rule(obstacle_distance['Near'] & angular_input['zero'],       
                  (linear_velocity['Low'],        angular_output['zero'])),
        ctrl.Rule(obstacle_distance['Near'] & angular_input['right'],      
                  (linear_velocity['Very_Low'],  angular_output['neg'])),
        ctrl.Rule(obstacle_distance['Near'] & angular_input['very_right'], 
                  (linear_velocity['Very_Low'],  angular_output['very_neg'])),

        # ── Midway: moderate speed, moderate turn ────────────────────
        ctrl.Rule(obstacle_distance['Midway'] & angular_input['very_left'],  
                  (linear_velocity['Low'],    angular_output['very_pos'])),
        ctrl.Rule(obstacle_distance['Midway'] & angular_input['left'],       
                  (linear_velocity['Low'],    angular_output['pos'])),
        ctrl.Rule(obstacle_distance['Midway'] & angular_input['zero'],       
                  (linear_velocity['Medium'], angular_output['zero'])),
        ctrl.Rule(obstacle_distance['Midway'] & angular_input['right'],      
                  (linear_velocity['Low'],    angular_output['neg'])),
        ctrl.Rule(obstacle_distance['Midway'] & angular_input['very_right'], 
                  (linear_velocity['Low'],    angular_output['very_neg'])),

        # ── Far: faster speed, gentle correction ─────────────────────
        ctrl.Rule(obstacle_distance['Far'] & angular_input['very_left'],  
                  (linear_velocity['Medium'], angular_output['pos'])),
        ctrl.Rule(obstacle_distance['Far'] & angular_input['left'],       
                  (linear_velocity['Medium'], angular_output['pos'])),
        ctrl.Rule(obstacle_distance['Far'] & angular_input['zero'],       
                  (linear_velocity['High'],   angular_output['zero'])),
        ctrl.Rule(obstacle_distance['Far'] & angular_input['right'],      
                  (linear_velocity['Medium'], angular_output['neg'])),
        ctrl.Rule(obstacle_distance['Far'] & angular_input['very_right'], 
                  (linear_velocity['Medium'], angular_output['neg'])),

        # ── Very_Far: full speed, small corrections ───────────────────
        ctrl.Rule(obstacle_distance['Very_Far'] & angular_input['very_left'],  
                  (linear_velocity['High'],      angular_output['pos'])),
        ctrl.Rule(obstacle_distance['Very_Far'] & angular_input['left'],       
                  (linear_velocity['High'],      angular_output['pos'])),
        ctrl.Rule(obstacle_distance['Very_Far'] & angular_input['zero'],       
                  (linear_velocity['Very_High'], angular_output['zero'])),
        ctrl.Rule(obstacle_distance['Very_Far'] & angular_input['right'],      
                  (linear_velocity['High'],      angular_output['neg'])),
        ctrl.Rule(obstacle_distance['Very_Far'] & angular_input['very_right'], 
                  (linear_velocity['High'],      angular_output['neg'])),
    ]

    miso_ctrl = ctrl.ControlSystem(rules)
    self.sim = ctrl.ControlSystemSimulation(miso_ctrl)