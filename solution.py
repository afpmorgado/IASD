#Our proposed Solution for the Fleet Problem, based on A* Search Algorithm.
#Authors: Diogo Reganha, André Morgado, Rúben Cavaco

from utils import *
import search
import copy

threshold1 = 2 #threshold
threshold2 = 2 #threshold
flag_continue = 0

def max(arg1, arg2):
    if arg1 > arg2:
        return arg1
    else:
        return arg2


class Vehicle:

    def __lt__(self, other_state):
        return self.time < other_state.time

    def __init__ (self, vehicle_id, vehicle_info):
        self.id = vehicle_id
        self.seats = vehicle_info[0]
        self.position = vehicle_info[1]
        self.time = vehicle_info[2]
        self.current_requests = []
        self.solved_requests =  []
        self.completed_actions = []
        self.acc_cost = 0
        
    
class FleetProblem (search.Problem):
    def __init__(self): 
        self.R = (())
        self.A = [[]]
        self.V = []
        self.Nr = 0
        self.Np = 0
        self.Nv = 0
        self.initial = ()

    def get_initial_state(self, flag = 0):
        state = []
        used_vehicles = []
        carfleet = []
        state.append(self.V[0][3])
        for car_index in range (self.Nv):
            carfleet.append(Vehicle(self.V[car_index][3], self.V[car_index]))
        state.append(tuple(carfleet))
        if flag == 1:
            used_vehicles.append(-1)
        state.append(tuple(used_vehicles))
        state = tuple (state)
        return state

    def actions (self, state): #available actions
        global threshold1
        global threshold2
        global flag_continue
        available_actions = []
        available_pickups = []
        available_dropoffs = []
        action_time = 0
        for i in range (self.Nv):
            if state[1][i].id == state[0]:
                vehicle_id = i
                break
        if len(state[1][vehicle_id].current_requests) > 0:
            for request_idx in state[1][vehicle_id].current_requests:
                if request_idx not in state[1][vehicle_id].solved_requests and request_idx in state[1][vehicle_id].current_requests:
                    if state[1][vehicle_id].position == self.R[request_idx][2]:
                        available_actions = []
                        time = max ( self.R[request_idx][2], state[1][vehicle_id].time)
                        available_actions.append(["Dropoff", time, request_idx, state[0]])
                        available_actions = tuple(available_actions)
                        return available_actions
                    if len (state[2]) > 0:
                        available_actions = []
                        time = state[1][vehicle_id].time + self.A[state[1][vehicle_id].position][self.R[request_idx][2]]
                        available_actions.append(["Dropoff", time, request_idx, state[0]])
                        available_actions = tuple(available_actions)
                        return available_actions
                    available_dropoffs.append (("Dropoff", state[1][vehicle_id].time + self.A[state[1][vehicle_id].position][self.R[request_idx][2]] , request_idx, state[0]))
    
        for car_idx in range (0, self.Nv):
            #print(self.Nv, self.Nr)
            if self.Nv == self.Nr:
                if car_idx in state[2]:
                    continue
            for request_idx in range (0, self.Nr):
                for car_idx2 in range (0, self.Nv):
                    if request_idx in state[1][car_idx2].current_requests or request_idx in state[1][car_idx2].solved_requests:
                        flag_continue = 1
                        break
                if flag_continue == 1:
                    flag_continue = 0
                    continue
                if request_idx not in state[1][car_idx].solved_requests and request_idx not in state[1][car_idx].current_requests:
                    if state[1][car_idx].seats - self.R[request_idx][3] >= 0:
                        action_time = max(state[1][car_idx].time + self.A[state[1][car_idx].position][self.R[request_idx][1]], self.R[request_idx][0])
                        available_pickups.append (("Pickup", action_time, request_idx, state[1][car_idx].id))
                        #print ("car_id", car_idx)

                            
        available_pickups = sorted(available_pickups, key=lambda x: x[1])
        available_dropoffs = sorted(available_dropoffs, key=lambda x: x[1])
        if len(available_pickups) > 0:
            best_pickup = available_pickups[0]
            count = 0
            for i in range (len(available_pickups)):
                if available_pickups[i][1] == best_pickup[1]:
                    count += 1
            if count > threshold1:
                threshold1 = count
            else:
                threshold1 = 1
        if len(available_dropoffs) > 0:
            best_dropoff = available_dropoffs[0]
            count = 0
            for i in range (len(available_dropoffs)):
                if available_dropoffs[i][1] == best_dropoff[1]:
                    count += 1
            if count > threshold2:
                threshold2 = count
            else:
                threshold2 = 1
        available_actions = available_pickups[0:threshold1] + available_dropoffs[0:threshold2]
        return available_actions

    def cost_so_far (self, new_state, action, vehicle_id):
        #print (state[1][vehicle_id].time, self.R [action[2]][0], self.A [self.R[action[2]][1]][self.R[action[2]][2]])
        dr = abs (new_state[1][vehicle_id].time - self.R [action[2]][0] - self.A [self.R[action[2]][1]][self.R[action[2]][2]])
        if -(10**-6) < dr < 10**-6:
            dr = 0
        #print(dr)
        return dr

    def result (self, state, action):
        new_state = copy.deepcopy(state)
        new_state = list(new_state)
        new_state[0] = action[3]
        for i in range (self.Nv):
            if state[1][i].id == action[3]:
                vehicle_id = i
                break
    

        if action[0] == "Pickup":
            if  state [1][vehicle_id].position != self.R[action[2]][1]: #se a posiçao nao for a do pickup, move
                new_state [1][vehicle_id].time += self.A [state[1][vehicle_id].position][self.R[action[2]][1]]
                new_state [1][vehicle_id].position = self.R[action[2]][1]

            if  new_state[1][vehicle_id].time < self.R[action[2]][0]: #se o tempo nao for o do pickup, wait
                new_state[1][vehicle_id].time = self.R[action[2]][0]

            new_state[1][vehicle_id].seats =  state[1][vehicle_id].seats - self.R[action[2]][3] #atualiza os lugares disponiveis
            new_state[1][vehicle_id].current_requests.append(action[2])
            if len(state[2]) > 0:
                new_state[2] = list(new_state[2])
                if vehicle_id not in new_state[2]:
                    new_state[2].append(vehicle_id)
                new_state[2] = tuple(new_state[2])
        
        elif action[0] == "Dropoff":
            if state[1][vehicle_id].position != self.R[action[2]][2]: #se a posiçao nao for a do dropoff, move
                new_state[1][vehicle_id].time =  state[1][vehicle_id].time + self.A [state[1][vehicle_id].position][self.R[action[2]][2]]
                new_state[1][vehicle_id].position = self.R[action[2]][2]

            new_state[1][vehicle_id].seats =  state[1][vehicle_id].seats + self.R[action[2]][3]

            new_state[1][vehicle_id].current_requests.remove(action[2])
            new_state[1][vehicle_id].solved_requests.append(action[2])
            new_state [1][vehicle_id].acc_cost += self.cost_so_far (new_state, action, vehicle_id)
        new_state[1][vehicle_id].completed_actions.append((action[0], action[3], action [2], new_state[1][vehicle_id].time))

        new_state = tuple(new_state)
        return new_state


    def goal_test(self, state):
        total_sum = 0
        for car_index in range (0, self.Nv):
            #print (state[1])
            if len( state[1][car_index].solved_requests ) > 0:
                total_sum += len( state[1][car_index].solved_requests )

        if total_sum == self.Nr:
            return True


    def handle_P (self, lines, num, line_number):
        self.Np = int(num) #[1]
        self.A = [[0 for _ in range(self.Np)] for _ in range(self.Np)] #Matrix (List of Lists) initialization with Zeros.


        for i in range ( 1, self.Np): #[2]
            column = self.Np
            line_number += 1
            numbers = lines [line_number - 1].split()
            while (column > i ):
                self.A[i - 1][ column - 1] =  float (numbers [ (column - i) - 1]) #3
                self.A[column - 1][i - 1] = self.A[i - 1][ column - 1] #4
                column -= 1
            column = self.Np
            i += 1


    def handle_R (self, lines, num, line_number):
        self.Nr = int(num) #[1]
        temp_List_R = [[0 for _ in range(4)] for _ in range(self.Nr)]


        for i in range (0, self.Nr):
            column = 0
            line_number += 1
            line = lines [ line_number - 1 ]
            numbers = line.split()
            for number in numbers:
                if column == 0:
                    temp_List_R[i][column] = float (numbers [column]) #[2]
                else:
                    temp_List_R[i][column] = int (numbers [column]) #[3]
                column += 1
        self.R = tuple (temp_List_R) #[4]



    def handle_V (self, lines, num, line_number):
        self.Nv = int(num) #[1]
        t = 0 #initial_time
        p = 0 #initial_position
        for i in range (self.Nv):
            seats = int(lines[(line_number - 1) + 1])
            self.V.append ([seats, p, t, i ]) #[2]
            line_number += 1


    def load ( self, fh ):
        lines = fh.readlines()
        line_number = 0
        for line in lines:
            line_number += 1
            words = line.split()
            if len (words) == 0:
                continue #Skips if line is empty
            first_word = words[0]
            if first_word == "#":
                continue #Ignores comments
            elif first_word == "P": #[1]
                self.handle_P (lines, words[1], line_number) #words[1] = Np
            elif first_word == "R": #[2]
                self.handle_R (lines, words[1], line_number) #words[1] = Nr
            elif first_word == "V": #[3]
                self.handle_V (lines, words[1], line_number) #words[1] = Nv
        sorted_vehicles = sorted(self.V, key=lambda v: v[0], reverse=True)
        if self.Nv >= self.Nr:
            self.V = sorted_vehicles[0:self.Nr]
            self.Nv = self.Nr
            self.initial = self.get_initial_state(1)
        else:
            self.V = sorted_vehicles
            self.initial = self.get_initial_state()


    def solve(self):
        actions = []
        node = search.astar_search(self, self.h)
        for car_index in range (0,self.Nv):
            actions = actions + list(node.state[1][car_index].completed_actions)
        print(actions)
        return actions

    def path_cost(self, c, state1, action, state2):
        if action[0] == 'Dropoff':
            for R_idx, request in enumerate(self.R):
                if R_idx == action[2]:
                    break
            td_value = action[1]
            c += td_value - request[0] - self.A[request[1]][request[2]]  # Cost Value
        return c
    

    def h (self, state):
        for i in range (self.Nv):
            if state.state[1][i].id == state.state[0]:
                vehicle_id = i
                break
        time = 0
        acc_cost = 0
        completed_requests = 0
        for i in range (self.Nv):
            completed_requests += len(state.state[1][i].solved_requests)
            acc_cost += state.state[1][i].acc_cost
    
        if len (state.state[1][vehicle_id].solved_requests) > 0:
            time = self.R [state.state[1][vehicle_id].solved_requests[-1]][0]

        acc_cost += 10
        remaining_requests = len (self.R) - completed_requests
        h_value = (time) * remaining_requests
        print ("remaining", remaining_requests)
        return h_value

    """
    def h (self, state):
        h_value = 0
        completed_requests = 0
        acc_cost = 0
        avg_time = 0
        biggest_time = 0
        time = 0

        for i in range (self.Nv):
            completed_requests += len(state.state[1][i].solved_requests)
            acc_cost += state.state[1][i].acc_cost
            time += state.state[1][i].time
            if state.state[1][i].time > biggest_time:
                biggest_time = state.state[1][i].time
        avg_time = time / self.Nv
        remaining_requests = len (self.R) - completed_requests
        h_value = (((10 * acc_cost + 1) + avg_time*10 + biggest_time * 100 ) ** (remaining_requests) ) - 1
        return h_value
    """

    def cost (self, sol):
        total_sum = 0
        #print(sol)
        for r_id in range (len(self.R)):
            dropoff_r = [item for item in sol if item[0] == 'Dropoff' and item[2] == r_id] #[1]
            td = dropoff_r [0][3] #[2]
            t = self.R [r_id][0] #[3]
            Tod = self.A [self.R[r_id][1]][self.R[r_id][2]]#[4]
            dr = td - t - Tod #[5]
            total_sum += dr 
        return total_sum #Returns total cost to main
    



def main ():
    fh = open("input.txt" , "r")
    problem = FleetProblem ()
    problem.load (fh)
    solution = problem.solve ()
    cost = problem.cost (solution)
    print(cost)

if __name__ == "__main__":
    main()
