# -*- mode: python ; coding: utf-8 -*-

"""
PyInstaller spec file for xDOF Robotics Toolkit
"""

block_cipher = None

# List all Python files that need to be included
python_files = [
    'robotics_app.py',
    'robotics_toolkit.py',
    'motor_selection_gui_advanced.py',
    'dh_from_image.py',
    'config.py',
    'd_h_table.py',
    'utils.py',
    'fk.py',
    'invk.py',
    'validation.py',
    'trajectory_planning.py',
    'visualization.py',
    'motor_selection.py',
]

# Data files to include (documentation, etc.)
datas = [
    ('MOTOR_PLACEMENT_EXPLANATION.md', '.'),
    ('README.md', '.'),
    ('FINAL_SUMMARY.md', '.'),
]

# Hidden imports that PyInstaller might miss
hiddenimports = [
    'numpy',
    'numpy.core',
    'numpy.core._methods',
    'numpy.lib',
    'numpy.lib.format',
    'matplotlib',
    'matplotlib.pyplot',
    'matplotlib.backends.backend_tkagg',
    'mpl_toolkits',
    'mpl_toolkits.mplot3d',
    'scipy',
    'scipy.optimize',
    'scipy.interpolate',
    'tkinter',
    'tkinter.ttk',
    'tkinter.scrolledtext',
    'PIL',
    'PIL.Image',
    'PIL.ImageTk',
]

a = Analysis(
    ['robotics_app.py'],
    pathex=[],
    binaries=[],
    datas=datas,
    hiddenimports=hiddenimports,
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=[
        'test',
        'tests',
        'pytest',
        'unittest',
    ],
    win_no_prefer_redirects=False,
    win_private_assemblies=False,
    cipher=block_cipher,
    noarchive=False,
)

pyz = PYZ(a.pure, a.zipped_data, cipher=block_cipher)

exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.zipfiles,
    a.datas,
    [],
    name='xDOF_Robotics_Toolkit',
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=True,
    upx_exclude=[],
    runtime_tmpdir=None,
    console=True,  # Set to False to hide console window
    disable_windowed_traceback=False,
    argv_emulation=False,
    target_arch=None,
    codesign_identity=None,
    entitlements_file=None,
    icon=None,  # Add icon file path here if you have one: icon='icon.ico'
)
