
# Heuristic 2 - Manhattan distance
# a: input 2D array
# b: goal 2D array
# Returns the sum of the distances between matching blocks measured along axes at right angles. 

def h2(a,b):

    h = 0

    #iterate through each input block
    for i in range(3):
        for j in range(3):
            num = a[i][j]

            #find position of matching block
            for n in range(3):
                for m in range(3):
                    if b[n][m] == num:
                        h += (abs(i-n) + abs(j-m))

            #add distance between two blocks along axes at right angles to h-value
    return h
