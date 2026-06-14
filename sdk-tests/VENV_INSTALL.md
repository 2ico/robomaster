# Virtual Environment Setup

From this folder, create and activate a virtual environment:

```sh
python3 -m venv .venv
source .venv/bin/activate
```

Install the project dependencies:

```sh
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

Run the threaded driving script:

```sh
python drive_simple_threaded.py --ip YOUR_ROBOT_IP
```

On some Linux distributions, you may need to install venv support first:

```sh
sudo apt install python3-venv
```
