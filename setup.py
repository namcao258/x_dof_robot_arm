# -*- coding: utf-8 -*-
"""
xDOF Robotics Toolkit - Setup Script
Install this package to use in other projects
"""

from setuptools import setup, find_packages
import os

# Read README for long description
def read_file(filename):
    """Read file contents"""
    filepath = os.path.join(os.path.dirname(__file__), filename)
    if os.path.exists(filepath):
        with open(filepath, 'r', encoding='utf-8') as f:
            return f.read()
    return ''

setup(
    name='xdof-robotics-toolkit',
    version='2.0.0',

    description='Professional robotics toolkit for forward/inverse kinematics, motor selection, and trajectory planning',
    long_description=read_file('README.md'),
    long_description_content_type='text/markdown',

    author='xDOF Robotics Team',
    author_email='contact@xdof-robotics.com',
    url='https://github.com/yourusername/xdof_robotarm',

    # Package discovery
    py_modules=[
        'robotics_toolkit',
        'd_h_table',
        'fk',
        'invk',
        'utils',
        'config',
        'validation',
        'trajectory_planning',
        'visualization',
        'motor_selection',
        'motor_selection_gui_advanced',
        'dh_from_image',
        'launcher',
        'robotics_app',
    ],

    # Dependencies
    install_requires=[
        'numpy>=1.20.0',
        'matplotlib>=3.3.0',
        'scipy>=1.7.0',
    ],

    extras_require={
        'gui': ['pillow>=8.0.0'],
        'build': ['pyinstaller>=5.0.0'],
        'dev': [
            'pytest>=6.0.0',
            'black>=21.0',
            'flake8>=3.9.0',
        ],
    },

    # Python version requirement
    python_requires='>=3.7',

    # Classification
    classifiers=[
        'Development Status :: 4 - Beta',
        'Intended Audience :: Science/Research',
        'Intended Audience :: Developers',
        'Topic :: Scientific/Engineering :: Mathematics',
        'Topic :: Scientific/Engineering :: Physics',
        'Topic :: Software Development :: Libraries :: Python Modules',
        'License :: OSI Approved :: MIT License',
        'Programming Language :: Python :: 3',
        'Programming Language :: Python :: 3.7',
        'Programming Language :: Python :: 3.8',
        'Programming Language :: Python :: 3.9',
        'Programming Language :: Python :: 3.10',
        'Programming Language :: Python :: 3.11',
    ],

    keywords='robotics kinematics forward-kinematics inverse-kinematics DH-parameters robot-arm motor-selection trajectory-planning',

    # Entry points for command-line scripts
    entry_points={
        'console_scripts': [
            'xdof-gui=motor_selection_gui_advanced:main',
            'xdof-launcher=launcher:main',
            'xdof-app=robotics_app:main',
        ],
    },

    # Include additional files
    package_data={
        '': ['*.md', '*.txt', '*.bat', '*.spec'],
    },

    # Project URLs
    project_urls={
        'Documentation': 'https://github.com/yourusername/xdof_robotarm/blob/main/README.md',
        'Source': 'https://github.com/yourusername/xdof_robotarm',
        'Bug Reports': 'https://github.com/yourusername/xdof_robotarm/issues',
    },

    # License
    license='MIT',

    # Zip safe
    zip_safe=False,
)
