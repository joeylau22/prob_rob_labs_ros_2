#!/usr/bin/env python3
"""Build the course code ZIP and a flat, complete review ZIP."""
from pathlib import Path
from shutil import copy2
from zipfile import ZipFile, ZIP_DEFLATED
import pymupdf

root = Path(__file__).resolve().parent
sub = root / 'submission'
review = root.parent / 'reviewed'
pdf_path = review / 'Lab5_Report_Reviewed.pdf'
with pymupdf.open(pdf_path) as pdf:
    metadata = pdf.metadata
    if metadata.get('author') != 'Jia Guo':
        metadata['author'] = 'Jia Guo'
        pdf.set_metadata(metadata)
        pdf_path = review / 'Lab5_Report_Final.pdf'
        if not pdf_path.exists():
            pdf.save(pdf_path)
copy2(review / 'Lab5_Report_Reviewed.docx', sub / 'Lab5_Report.docx')
copy2(pdf_path, sub / 'Lab5_Report.pdf')

code = ['README.md', 'vision_geometry.py', 'measurement_node.py',
        'error_node.py', 'scan_driver.py', 'fit_variance.py',
        'variance_model.py', 'plot_rotation_check.py',
        'plot_error_window.py', 'replay_errors.py',
        'test_vision_geometry.py', 'test_variance_model.py',
        'test_fit_variance.py', 'variance_model.json']
with ZipFile(sub / 'Lab5_Code_Bundle.zip', 'w', ZIP_DEFLATED) as z:
    for name in code:
        z.write(root / name, name)

flat = ['Lab5_Report.pdf', 'Lab5_Report.docx',
        'lab5_cyan_measurements.csv', 'rqt_plot_errors.png',
        'error_characterization.png', 'rotation_distance.png',
        'error_window_20s.png', 'variance_model.json',
        'SUBMISSION_CHECKLIST.md']
out = review / 'Lab5_Reviewed.zip'
with ZipFile(out, 'w', ZIP_DEFLATED) as z:
    for name in flat:
        z.write(sub / name, f'Lab5/{name}')
    for name in code:
        if name == 'variance_model.json':
            continue
        z.write(root / name, f'Lab5/{name}')
print(out)
