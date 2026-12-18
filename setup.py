"""Install the checkout's runtime dependencies, with optional development tools."""
from setuptools import setup


setup(
    name="bxi-navigation-web",
    version="0.0.0",
    python_requires=">=3.10",
    packages=[],
    install_requires=[
        "numpy==1.26.4",
        "scipy==1.15.3",
        "PyYAML==6.0.2",
        "Pillow==9.0.1",
        "httpx==0.28.1",
        "httpcore==1.0.9",
        "h11==0.16.0",
        "certifi==2026.11.20",
        "idna==3.22",
        "exceptiongroup==1.3.2",
        "anyio==4.16.0",
        "typing_extensions==4.16.0",
        "websockets==15.0.1",
        "websocket-client==1.9.0",
    ],
    extras_require={"dev": ["pytest", "playwright==1.65.2"]},
)
