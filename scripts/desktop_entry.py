import sys
from airsim_studio.web_server import main
if "--web" not in sys.argv and "--desktop" not in sys.argv:
    sys.argv.append("--desktop")
main()
