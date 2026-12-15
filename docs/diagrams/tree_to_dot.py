#!/usr/bin/env python3
# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
"""Draw the behavior tree of the cycle as a Graphviz graph, root on top.

Usage: python3 tree_to_dot.py pick_and_place.xml [--root NAME] [--collapse NAME] [--no-legend] > tree.dot
       dot -Tpng -Gdpi=110 tree.dot -o ../images/tree.png
--root draws only the subtree of the node NAME, --collapse draws the node NAME without its children.
"""

import argparse
import xml.etree.ElementTree as ET

CONTROL = {"Sequence", "Fallback", "ReactiveSequence"}
DECORATOR = {"RetryUntilSuccessful", "ForceFailure", "LoopPickTargets"}
CONDITION = {"EStopReleased", "HoldsPart", "LastErrorIs"}
STOP = {"RaiseAlarm", "AlwaysFailure"}

# fill, border
STYLE = {
    "control": ("#e9ecef", "#6c757d"),
    "decorator": ("#e8dcf7", "#7b5ea7"),
    "condition": ("#d4edda", "#2e7d32"),
    "action": ("#cfe2ff", "#3b6fb6"),
    "script": ("#f8f9fa", "#adb5bd"),
    "stop": ("#f8d7da", "#c62828"),
}


def kind(tag):
    if tag in CONTROL:
        return "control"
    if tag in DECORATOR:
        return "decorator"
    if tag in CONDITION:
        return "condition"
    if tag in STOP:
        return "stop"
    if tag == "Script":
        return "script"
    return "action"


def detail(element):
    """The one port worth showing, e.g. the motion of a move."""
    tag, attrs = element.tag, element.attrib
    if tag == "MoveTo":
        return attrs.get("motion", "")
    if tag == "Gripper":
        return "close" if attrs.get("close") == "true" else "open"
    if tag == "RetryUntilSuccessful":
        return f"{attrs.get('num_attempts')} attempts"
    if tag in ("LastErrorIs", "RaiseAlarm"):
        return f"code {attrs.get('code')}"
    if tag == "WaitForPart":
        return "timeout"
    if tag == "Script":
        return attrs.get("code", "")
    return ""


def escape(text):
    return text.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("xml")
    parser.add_argument("--root", help="draw only the subtree of this node")
    parser.add_argument("--collapse", help="draw this node without its children")
    parser.add_argument("--rankdir", default="TB")
    parser.add_argument("--no-legend", action="store_true")
    args = parser.parse_args()

    tree = ET.parse(args.xml).getroot().find("BehaviorTree")
    roots = [child for child in tree if isinstance(child.tag, str)]
    if args.root:
        roots = [e for e in tree.iter() if isinstance(e.tag, str) and e.get("name") == args.root]
    lines = [
        "digraph behavior_tree {",
        f"  rankdir={args.rankdir}; ordering=out; bgcolor=white; pad=0.2; nodesep=0.08; ranksep=0.3; splines=polyline;",
        '  node [fontname="Helvetica", fontsize=10, shape=box, style="rounded,filled", penwidth=1.1, margin="0.08,0.03"];',
        '  edge [color="#8a94a3", arrowsize=0.5];',
    ]
    counter = [0]

    def add(element):
        counter[0] += 1
        key = f"n{counter[0]}"
        tag = element.tag
        name = element.get("name", tag)
        fill, border = STYLE[kind(tag)]
        extra = detail(element)
        collapsed = name == args.collapse
        if collapsed:
            extra = "per part, see below"
        label = f"<<B>{escape(name)}</B><BR/><FONT POINT-SIZE='8' COLOR='#555555'>{tag}"
        label += f" · {escape(extra)}</FONT>>" if extra else "</FONT>>"
        shape = ', shape=ellipse, style="filled"' if kind(tag) == "condition" else ""
        lines.append(f'  {key} [label={label}, fillcolor="{fill}", color="{border}"{shape}];')
        for child in [] if collapsed else element:
            if isinstance(child.tag, str):  # skip comments
                lines.append(f"  {key} -> {add(child)};")
        return key

    for root in roots:
        add(root)

    legend = "".join(
        f"<TR><TD BGCOLOR='{STYLE[k][0]}' BORDER='1' COLOR='{STYLE[k][1]}' WIDTH='26' HEIGHT='12'></TD>"
        f"<TD ALIGN='LEFT'>{text}</TD></TR>"
        for k, text in (
            ("control", "control: Sequence, Fallback, ReactiveSequence"),
            ("decorator", "decorator: retry, loop, force failure"),
            ("condition", "condition"),
            ("action", "action: move, gripper, ..."),
            ("script", "script: counts the grip attempts"),
            ("stop", "alarm or abort"),
        )
    )
    if args.no_legend:
        lines.append("}")
        print("\n".join(lines))
        return
    lines.append(
        "  legend [shape=plaintext, style=\"\", margin=0, label=<<TABLE BORDER='1' COLOR='#dee2e6' CELLBORDER='0' "
        f"CELLSPACING='2' CELLPADDING='2' STYLE='rounded'><TR><TD COLSPAN='2' ALIGN='LEFT'><B>Legend</B></TD></TR>"
        f"{legend}</TABLE>>];"
    )
    lines.append("  legend -> n1 [style=invis];")
    lines.append("}")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
