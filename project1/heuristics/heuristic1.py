
# Heuristic 1 - misplaced tiles
# a: input 2D array
# b: goal 2D array
# Returns number of misplaced tiles between arrays (h-value)

def h1(a,b):
    h = 0
    for i in range(3):
        for j in range(3):
            if a[i][j] != b[i][j] and a[i][j] != 0:
                h += 1
    return h


