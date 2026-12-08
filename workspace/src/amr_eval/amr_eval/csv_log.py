"""결과 CSV 에 한 줄씩 덧붙인다. 파일이 없으면 머리글을 쓴다."""
import csv
import os


def append_row(path, row):
    path = os.path.expanduser(path)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    new = not os.path.exists(path)
    with open(path, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(row.keys()))
        if new:
            w.writeheader()
        w.writerow(row)
    return path
