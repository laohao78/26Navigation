```sh
bash sh/sim_nav.sh > sim_nav.log 2>&1
xrandr
xrandr --output DP-1 --mode 1920x1080 --rate 60.00
python run_exp.py -e my_omni -d omni
```