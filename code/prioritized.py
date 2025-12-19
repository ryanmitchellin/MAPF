import time as timer
from single_agent_planner import compute_heuristics, a_star, get_sum_of_cost


class PrioritizedPlanningSolver(object):
    """A planner that plans for each robot sequentially."""

    def __init__(self, my_map, starts, goals):
        """my_map   - list of lists specifying obstacle positions
        starts      - [(x1, y1), (x2, y2), ...] list of start locations
        goals       - [(x1, y1), (x2, y2), ...] list of goal locations
        """

        self.my_map = my_map
        self.starts = starts
        self.goals = goals
        self.num_of_agents = len(goals)

        self.CPU_time = 0

        # compute heuristics for the low-level search
        self.heuristics = []
        for goal in self.goals:
            self.heuristics.append(compute_heuristics(my_map, goal))

    def find_solution(self):
        """ Finds paths for all agents from their start locations to their goal locations."""

        start_time = timer.time()
        result = []
        constraints = []
        longest_path = 0
        num_open_cells = sum(len(row) - sum(row) for row in self.my_map)
        #1.2
        # constraints.append({'agent': 0, 'loc': [(1,5)], 'timestep': 4})
        #1.3
        # constraints.append({'agent': 0, 'loc': [(1,5)], 'timestep': 4})
        # constraints.append({'agent': 1, 'loc': [(1,2),(1,3)], 'timestep': 1})
        #1.4
        # constraints.append({'agent': 0, 'loc': [(1,5)], 'timestep': 10})
        # constraints.append({'agent': 1, 'loc': [(1,4)], 'timestep': 10})
        #1.5
        # constraints.append({'agent': 1, 'loc': [(1,2)], 'timestep': 1})
        # constraints.append({'agent': 1, 'loc': [(1,3)], 'timestep': 2})
        # constraints.append({'agent': 1, 'loc': [(1,4)], 'timestep': 2})
        # constraints.append({'agent': 1, 'loc': [(1,2)], 'timestep': 2})
        # constraints.append({'agent': 1, 'loc': [(1,4)], 'timestep': 3})
       
        for i in range(self.num_of_agents):  # Find path for each agent
            upper_bound = longest_path + num_open_cells
            path = a_star(self.my_map, self.starts[i], self.goals[i], self.heuristics[i],
                        i, constraints, upper_bound = upper_bound)
            #2.4
            if path is None:
                print("\n No solution! \n")
                self.CPU_time = timer.time() - start_time
                print("CPU time (s):    {:.2f}".format(self.CPU_time))
                print("Sum of costs before terminate:    {}".format(get_sum_of_cost(result)))
                raise BaseException('No solutions')
            result.append(path)

            ##############################
            # Task 2: Add constraints here
            #         Useful variables:
            #            * path contains the solution path of the current (i'th) agent, e.g., [(1,1),(1,2),(1,3)]
            #            * self.num_of_agents has the number of total agents
            #            * constraints: array of constraints to consider for future A* searches


            ##############################
            
            for timestep in range(len(path)):
                for agent in range(self.num_of_agents):
                    #2.1
                    constraints.append({
                        'agent': agent,
                        'loc':[path[timestep]],
                        'timestep': timestep
                    })
                    #2.2
                    constraints.append({
                        'agent': agent,
                        'loc':[path[timestep], path[timestep-1]],
                        'timestep': timestep
                    })

            #2.3
            for timestep in range(len(path), upper_bound):
                for agent in range(i + 1, self.num_of_agents):
                    constraints.append({
                        'agent': agent,
                        'loc':[path[-1]],
                        'timestep': timestep
                    })

        self.CPU_time = timer.time() - start_time

        print("\n Found a solution! \n")
        print("CPU time (s):    {:.2f}".format(self.CPU_time))
        print("Sum of costs:    {}".format(get_sum_of_cost(result)))
        print(result)
        return result
