import matplotlib.pyplot as plt
import csv

def load(file):
    x,y = [],[]
    with open(file) as f:
        r = csv.DictReader(f)
        for row in r:
            x.append(float(row["x"]))
            y.append(float(row["y"]))
    return x,y

px, py = load("path.csv")
tx, ty = load("trajectory.csv")

plt.plot(px, py, label="Dubins Path")
plt.plot(tx, ty, label="Vehicle Trajectory")

plt.scatter([px[0], px[-1]], [py[0], py[-1]])

plt.axis("equal")
plt.grid()
plt.legend()
plt.show()
