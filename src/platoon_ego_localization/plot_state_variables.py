import argparse
import pandas as pd
import matplotlib.pyplot as plt

def plot_kf_data(filename):
    # Read the CSV file
    #data = pd.read_csv(filename, delim_whitespace=True)
    data = pd.read_csv(filename)
    # Convert timestamp to pandas datetime for better plotting (optional)
    data['timestamp'] = pd.to_datetime(data['timestamp'], unit='ms')
    data['timestamp'] = data['timestamp'].astype('int64') // 1_000_000
    print(data)
    print(data.dtypes)	
    # Plot each variable
    plt.figure(figsize=(12, 8))

    plt.subplot(2, 1, 1)
    plt.plot(data['timestamp'].tolist(), data['x'].tolist(), label='x')
    plt.plot(data['timestamp'].tolist(), data['y'].tolist(), label='y')
    plt.plot(data['timestamp'].tolist(), data['yaw'].tolist(), label='yaw')
    plt.legend(loc='best')
    plt.title("Position (x, y, yaw) over time")

    plt.subplot(2, 1, 2)
    plt.plot(data['timestamp'].tolist(), data['x_dot'].tolist(), label='x_dot')
    plt.plot(data['timestamp'].tolist(), data['y_dot'].tolist(), label='y_dot')
    plt.plot(data['timestamp'].tolist(), data['yaw_dot'].tolist(), label='yaw_dot')
    plt.legend(loc='best')
    plt.title("Velocity (x_dot, y_dot, yaw_dot) over time")

    plt.xlabel("Timestamp")
    plt.tight_layout()
    plt.show()

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Plot KF data from CSV file")
    parser.add_argument("filename", type=str, help="Path to the CSV file")
    args = parser.parse_args()

    plot_kf_data(args.filename)
