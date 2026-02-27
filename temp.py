import matplotlib.pyplot as plt
import pandas as pd
import seaborn as sns

epochs = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10]
noNormalization = [0.7819, 0.6421, 0.7006, 0.7392, 0.8425, 0.8058, 0.7150, 0.8437, 0.6699, 0.7126]
normalization = [0.8437, 0.8437, 0.8437, 0.8437, 0.8437, 0.8437, 0.8437, 0.8437, 0.8437, 0.8437]

df = pd.DataFrame(
    {
        "Epochs": epochs,
        "Without": noNormalization,
        "Min-max": normalization,
    }
)


df_long = df.melt(
    id_vars="Epochs",
    value_vars=["Without", "Min-max"],
    var_name="Normalization",
    value_name="Value",
)

plt.figure(figsize=(10, 4))
sns.set_theme(style="whitegrid")
ax = sns.lineplot(data=df_long, x="Epochs", y="Value", hue="Normalization", marker="o")
ax.set_xlabel("Epochs")
ax.set_ylabel("Validation Accuracy")
ax.set_title("Validation Accuracy per Epoch")
plt.tight_layout()
plt.show()
