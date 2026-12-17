# SteerPy author, 2026.
"""Run the reader's files. Each one gets its own namespace, and errors name the right line."""

import inspect
import sys
import traceback
import types


class ReaderError(Exception):
    """A problem in one of the reader's files, with the place to fix it."""

    def __init__(self, filename, line, message):
        self.filename = filename
        self.line = line
        self.message = message
        place = f"{filename}, line {line}" if line else filename
        super().__init__(f"{place}: {message}")


def run_file(filename, source, names=None):
    """Execute one file and return the names it defines, plus the ones it was given."""
    module = types.ModuleType("steerpy_reader." + filename.removesuffix(".py"))
    module.__file__ = filename
    module.__dict__.update(names or {})
    sys.modules[module.__name__] = module   # dataclasses and pickle look their module up
    try:
        exec(compile(source, filename, "exec"), module.__dict__)
    except (Exception, SystemExit) as error:
        raise explain(error, {filename: module.__dict__}) from error
    return module.__dict__


def explain(error, files):
    """Turn an exception into a ReaderError. `files` maps each file name to its namespace."""
    if isinstance(error, ReaderError):
        return error
    if isinstance(error, SyntaxError) and error.filename in files:
        return ReaderError(error.filename, error.lineno, f"{type(error).__name__}: {error.msg}")

    filename, line = next(iter(files), "your code"), None
    for frame, number in traceback.walk_tb(error.__traceback__):
        if frame.f_code.co_filename in files:
            filename, line = frame.f_code.co_filename, number

    report = traceback.TracebackException.from_exception(error)
    message = "".join(report.format_exception_only()).strip()
    if isinstance(error, NameError):
        if filename == "simulate_one_step.py" and error.name in ("planner", "controller"):
            return ReaderError(f"{error.name}.py", None, f"{error.name}.py must define {error.name}(...)")
        message = _hint_other_file(error.name, filename, files) or message
    return ReaderError(filename, line, message)


def _hint_other_file(name, filename, files):
    for other, namespace in files.items():
        if other != filename and name in namespace:
            return (
                f"NameError: '{name}' is defined in {other}, but each file runs on its own. "
                f"Define it in {filename} too."
            )
    return None


def entry_point(function):
    """Accept simulate_one_step(car, world_model) or (car, sensors, world_model)."""
    positional = [
        p for p in inspect.signature(function).parameters.values()
        if p.kind in (p.POSITIONAL_ONLY, p.POSITIONAL_OR_KEYWORD)
    ]
    if len(positional) == 2:
        return lambda car, sensors, world_model: function(car, world_model)
    if len(positional) == 3:
        return function
    raise ReaderError(
        "simulate_one_step.py",
        function.__code__.co_firstlineno,
        "simulate_one_step must take (car, world_model) or (car, sensors, world_model)",
    )
