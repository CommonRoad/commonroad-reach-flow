import pandas as pd

# Read the CSV file
df = pd.read_csv("/home/daria/Downloads/0061_26.10.02_14_27_36_Seed42_GIT_6a7c39f_HISTORY_True_DEPTH_13.csv")

# Calculate mean and median of the 'Value' column
mean_value = df["Value"].mean()
median_value = df["Value"].median()

print(f"Mean: {mean_value}")
print(f"Median: {median_value}")
