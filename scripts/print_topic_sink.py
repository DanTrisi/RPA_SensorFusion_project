"""
A simple plugin that can be loaded with `mads python ... ` it simply prints the data of the topic it is subscribed, it is projected to print x,y,z position in subtopics ["Htracker"]["pose"]["position"]
"""

mads.agent_type = "sink"


def setup():
    pass


def deal_with_data():
    pos = mads.data["Htracker"]["pose"]["position"]
    line = f"{mads.topic}  x={pos[0]:+.3f}  y={pos[1]:+.3f}  z={pos[2]:+.3f}"
    # \r = torna a inizio riga, \x1b[2K = cancella la riga, end="" = niente a capo
    print("\r\x1b[2K" + line, end="", flush=True)
