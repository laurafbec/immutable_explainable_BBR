import os
import scikit_posthocs as sp
import pandas as pd

# Load the data
file_path = '../RawData/Processed_Data_Participants.xlsx'
df = pd.read_excel(file_path)

# Initialize results
posthoc_results = []
rows = []

# Iterate over each Scenario ID and Question ID
for scenario_id in sorted(df['Scenario ID'].unique()):
    for question_id in sorted(df['Question ID'].unique()):
        # Filter data for the current Scenario ID and Question ID
        filtered_data = df[(df['Scenario ID'] == scenario_id) & (df['Question ID'] == question_id)]

        # Pivot: rows = participants (blocks), columns = criteria (groups)
        pivot_data = filtered_data.pivot(index='Participant ID', columns='Criteria', values='Response')

        if pivot_data.shape[1] > 1:  # Ensure at least two groups
            # Nemenyi test comparing pairs of criteria (no transpose)
            p_values = sp.posthoc_nemenyi_friedman(pivot_data)

            posthoc_results.append({
                'Scenario ID': scenario_id,
                'Question ID': question_id,
                'Post-hoc P-Values': p_values
            })

            # One row per pair of criteria for the Excel file
            criteria = list(p_values.columns)
            for i in range(len(criteria)):
                for j in range(i + 1, len(criteria)):
                    rows.append({
                        'Scenario ID': scenario_id,
                        'Question ID': question_id,
                        'Criterion A': criteria[i],
                        'Criterion B': criteria[j],
                        'p-value': p_values.iloc[i, j],
                        'Significant (p<0.05)': p_values.iloc[i, j] < 0.05
                    })

# Print results
for result in posthoc_results:
    print(f"Scenario ID: {result['Scenario ID']}, Question ID: {result['Question ID']}")
    print(result['Post-hoc P-Values'])

# Save results to Excel
out = os.path.abspath('../RawData/Nemenyi_criteria.xlsx')
pd.DataFrame(rows).to_excel(out, index=False)
print("Results saved to:", out)
