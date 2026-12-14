"""Planning UI: build waypoint programs interactively, preview them, plan them.

Kept apart from the command-line client: nothing outside this package imports it.

Layers:
    model, planner_help, ik_choice, program_file  plain Python, no ROS (unit-tested)
    ros/                                           ROS adapters: messages, services, markers
    qt/                                            the window
    main                                           wiring and entry point (``planning_ui``)
"""
