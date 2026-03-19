from input.a_star_input import initial_states, goal_states
from heuristics.heuristic1 import h1
from heuristics.heuristic2 import h2
import numpy as np
import heapq


def astar_iterative(initial_state, goal_state, heuristic_type):
    #copy over the initial state to a temp array
    temp = np.array(initial_state)
    goal = np.array(goal_state)

    #priority queue for open list
    open_list = []
    counter = 0
    if heuristic_type == 1:
        heuristic = h1
    else:
        heuristic = h2
        #parameters are f_cost, g_cost, temp state, path 
    heapq.heappush(open_list, (heuristic(temp, goal), 0, counter, temp, [temp]))
    closed_set = set()
    open_set = {tuple(temp.flatten())}

    nodes_expanded = 0
    nodes_generated = 1

    while open_list:
        f_cost, g_cost, _, current_state, path = heapq.heappop(open_list)
        current_key = tuple(current_state.flatten())

        #skip if already expanded
        if current_key in closed_set:
            continue

        if np.array_equal(current_state, goal_state):
            return {
                "path": path,
                "nodes_generated": nodes_generated,
                "nodes_expanded": nodes_expanded
            }
        
        # alread expanded set
        nodes_expanded += 1
        closed_set.add(current_key)
        open_set.discard(current_key)

        #finding the blanks
        blank_row, blank_col = np.where(current_state == 0)
        blank_row, blank_col = blank_row[0], blank_col[0]

        

        #0 moves up
        if blank_row > 0:
            temp_state = np.array(current_state)
            temp_state[blank_row][blank_col], temp_state[blank_row - 1][blank_col] = \
                temp_state[blank_row - 1][blank_col], temp_state[blank_row][blank_col]

            state_key = tuple(temp_state.flatten())
            if state_key not in closed_set and state_key not in open_set:
                nodes_generated += 1
                temp_g = g_cost + 1
                temp_h = heuristic(temp_state, goal)
                temp_f = temp_g + temp_h
                counter += 1
                heapq.heappush(open_list, (temp_f, temp_g, counter, temp_state, path + [temp_state]))
                open_set.add(state_key)


        #0 moves down
        if blank_row < 2:
            temp_state = np.array(current_state)
            temp_state[blank_row][blank_col], temp_state[blank_row + 1][blank_col] = \
                temp_state[blank_row + 1][blank_col], temp_state[blank_row][blank_col]

            state_key = tuple(temp_state.flatten())
            if state_key not in closed_set and state_key not in open_set:
                nodes_generated += 1
                temp_g = g_cost + 1
                temp_h = heuristic(temp_state, goal)
                temp_f = temp_g + temp_h
                counter += 1
                heapq.heappush(open_list, (temp_f, temp_g, counter, temp_state, path + [temp_state]))
                open_set.add(state_key)
            
            
        #0 moves left
        if blank_col > 0:
            temp_state = np.array(current_state)
            temp_state[blank_row][blank_col], temp_state[blank_row][blank_col - 1] = \
                temp_state[blank_row][blank_col - 1], temp_state[blank_row][blank_col]

            state_key = tuple(temp_state.flatten())
            if state_key not in closed_set and state_key not in open_set:
                nodes_generated += 1
                temp_g = g_cost + 1
                temp_h = heuristic(temp_state, goal)
                temp_f = temp_g + temp_h
                counter += 1
                heapq.heappush(open_list, (temp_f, temp_g, counter, temp_state, path + [temp_state]))
                open_set.add(state_key)

        #0 moves right
        if blank_col < 2:
            temp_state = np.array(current_state)
            temp_state[blank_row][blank_col], temp_state[blank_row][blank_col + 1] = \
                temp_state[blank_row][blank_col + 1], temp_state[blank_row][blank_col]

            state_key = tuple(temp_state.flatten())
            if state_key not in closed_set and state_key not in open_set:
                nodes_generated += 1
                temp_g = g_cost + 1
                temp_h = heuristic(temp_state, goal)
                temp_f = temp_g + temp_h
                counter += 1
                heapq.heappush(open_list, (temp_f, temp_g, counter, temp_state, path + [temp_state]))
                open_set.add(state_key)

    return "No solution found"
            

# #testing the inputs 
# for i in range(len(initial_states)):
#     result = astar_iterative(initial_states[i], goal_states[i], 2)
#     print("Test Case", i+1)
#     if result == "No solution found":
#         print(result)
#     else:
#         print("Path to solution:")
#         for step in result["path"]:
#             print(step)
#         print("Nodes Generated:", result["nodes_generated"])
#         print("Nodes Expanded:", result["nodes_expanded"])
#         print()
            
def get_input_choice():
    #This method will ask them to choose between pregenerated cases or entering their own case
    print("\n A* Search algorithm for 8-puzzle problem")
    print("Please choose an option:")
    print("1. Use pregenerated test cases")
    print("2. Enter your own test case")

    while True:
        choice = input("Your choice(1 or 2): ")
        if choice in ['1', '2']:
            return choice
        else:
            print("Invalid choice. Please choose 1 or 2")
            
# def get_heuristic_choice():
#     #This method will ask the user to choose between the two heuristics
#     print("\nPlease choose a heuristic:")
#     print("1. Heuristic (Misplaced Tiles)")
#     print("2. Heuristic (Manhattan Distance)")

#     while True:
#         choice = input("Your choice(1 or 2): ")
#         if choice in ['1', '2']:
#             return choice
#         else:
#             print("Invalid choice. Please choose 1 or 2")

def get_pregen_cases():
    #This method will print the pregenerated cases and ask the user to choose one
    print("\n" + "--------------------")
    print("Available Pregenerated Test Cases:")
    print("--------------------")
    for i in range(len(initial_states)):
        print(f"\nTest Case {i+1}")
        print("Initial State:")
        print("\n" + "--------------------")
        for row in initial_states[i]:
            print("| " + " ".join(str(tile) for tile in row) + " |")
        print("--------------------")
        print("Goal State:")
        print("\n" + "--------------------")
        for row in goal_states[i]:
            print("| " + " ".join(str(tile) for tile in row) + " |")
        print("--------------------")
    
    while True:
        try:
            case_num = int(input("\nEnter the number of the test case you want to run (1, 2, 3 or 4): ").strip())
            if case_num in [1, 2, 3, 4]:
                return initial_states[case_num-1], goal_states[case_num-1]
            print("Invalid choice. Please enter 1, 2, 3 or 4.")
        except ValueError:
            print("Invalid input. Please enter a number (1, 2, 3 or 4).")
        
        

def get_input_case(arg):
    #This method takes user input to return a 8-tile problem state

    print(arg)

    matrix = []
 
    while len(matrix) < 3:
        if len(matrix) < 3:
            row_input = input(f"Row {len(matrix) + 1}: ").strip()
            try:
                row = [int(x) for x in row_input.split()]
                if len(row) != 3:
                    print("Please enter exactly 3 numbers per row.")
                    continue
                matrix.append(row)
            except ValueError:
                print("Invalid input. Please enter 3 numbers separated by spaces.")
    
    return matrix

def confirm_inputs(initial_state, goal_state):
    #This method will print the inputed states and confirm with the user if this is correct before running the algorithm
    print("\n" + "--------------------")
    print("This is your Selected States:")
    print("--------------------")
    print("Initial State:")
    for row in initial_state:
        print("| " + " ".join(str(tile) for tile in row) + " |")
    print("--------------------")
    print("Goal State:")
    for row in goal_state:
        print("| " + " ".join(str(tile) for tile in row) + " |")
    print("--------------------")

    while True:
        confirm = input("Are these states correct? (y/n): ").strip().lower()
        if confirm == 'y':
            return True
        elif confirm == 'n':
            return False
        else:
            print("Invalid input. Please enter 'y' for yes or 'n' for no.")
    
    
    
if __name__ == "__main__":
    choice = get_input_choice()
    if choice == '1':
        #get pregen cases
        initial_state, goal_state = get_pregen_cases()
    else:
        #get user input case
        print("Input each row of the tile state delimited with spaces. Please use the numbers 0-8 once. Use 0 for the empty tile:")
        initial_state = get_input_case("Please enter the initial state you want to test: ")
        goal_state = get_input_case("Please enter the goal state you want to test: ")
    
    #Confirm states before running algorithm
    while not confirm_inputs(initial_state, goal_state):
        if choice == "2":
            redo = input("Do you want to re-enter the states? (y/n): ").strip().lower()
            if redo == 'y':
                initial_state = get_input_case("Please enter the initial state you want to test: ")
                goal_state = get_input_case("Please enter the goal state you want to test: ")
            else:
                if choice == '1':
                    #get pregen cases
                    initial_state, goal_state = get_pregen_cases()
                else:
                    #get user input case
                    initial_state = get_input_case("Please enter the initial state you want to test: ")
                    goal_state = get_input_case("Please enter the goal state you want to test: ")
        else:
            #choosing pregen cases
            initial_state, goal_state = get_pregen_cases()

    #Get heuristic choice
    # heuristic_choice = get_heuristic_choice()

    # if heuristic_choice == '1':
    #     opposite_heuristic = 2
    # elif heuristic_choice == '2':
    #     opposite_heuristic = 1

    #This runs A* from choices
    print("\n" + "--------------------")
    print("Running A* Search...")
    print("--------------------")
    result = astar_iterative(initial_state, goal_state, 1)
    result2 = astar_iterative(initial_state, goal_state, 2)

    print("\n" + "--------------------")
    print("Results: ")
    print("--------------------")
    if result == "No solution found":
        print(result)
    else:
        print("Heuristic: Misplaced Tiles")
        print("Path to solution:")
        for step in result["path"]:
            for row in step:
                print("| " + " ".join(str(tile) for tile in row) + " |")
            print("---------")
        print("Nodes Generated:", result["nodes_generated"])
        print("Nodes Expanded:", result["nodes_expanded"])
        print("\n" + "Heuristic: Manhattan Distance")
        print("Path to solution:")
        for step in result2["path"]:
            for row in step:
                print("| " + " ".join(str(tile) for tile in row) + " |")
            print("---------")
        print("Nodes Generated:", result2["nodes_generated"])
        print("Nodes Expanded:", result2["nodes_expanded"])
    print("--------------------")
print("\n--------------------")
print("Summary of A* Search Results")
print("--------------------")
print(f"{'Heuristic':<20} {'Solution Found':<15} {'Nodes Generated':<17} {'Nodes Expanded':<16} {'Path Length':<12}")
print("-" * 85)

# Misplaced Tiles
if result == "No solution found":
    print(f"{'Misplaced Tiles':<20} {'No':<15} {'-':<17} {'-':<16} {'-':<12}")
else:
    path_length = len(result["path"]) - 1
    print(f"{'Misplaced Tiles':<20} {'Yes':<15} {result['nodes_generated']:<17} {result['nodes_expanded']:<16} {path_length:<12}")

# Manhattan Distance
if result2 == "No solution found":
    print(f"{'Manhattan Distance':<20} {'No':<15} {'-':<17} {'-':<16} {'-':<12}")
else:
    path_length2 = len(result2["path"]) - 1
    print(f"{'Manhattan Distance':<20} {'Yes':<15} {result2['nodes_generated']:<17} {result2['nodes_expanded']:<16} {path_length2:<12}")

print("-" * 85)
