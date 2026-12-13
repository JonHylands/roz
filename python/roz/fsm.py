"""Finite state machine used by the navigators."""

from .log import log
from .support import millis


class State:

    def __init__(self, name, short_name=None, enter=None, update=None, exit=None):
        self.name = name
        self.short_name = short_name or name
        self._enter = enter
        self._update = update
        self._exit = exit
        self.start_time = None

    def enter(self):
        self.start_time = millis()
        if self._enter is not None:
            self._enter()

    def update(self):
        if self._update is not None:
            self._update()

    def exit(self):
        if self._exit is not None:
            self._exit()

    def elapsed_time(self):
        """Milliseconds since this state was entered."""
        return millis() - self.start_time

    @property
    def telemetry_description(self):
        return self.short_name

    def __repr__(self):
        return 'State({})'.format(self.name)


class FiniteStateMachine:

    def __init__(self, start_state, name='', log_changes=True):
        self.name = name
        self.start_state = start_state
        self._current_state = None
        self.next_state = None
        self.need_to_trigger_enter = True
        self.cycle_count = 0
        self.log_changes = log_changes

    @property
    def current_state(self):
        return self.start_state if self._current_state is None else self._current_state

    def log(self, message):
        if self.log_changes:
            log('{} - {}'.format(self.name, message), 'FSM')

    def transition_to(self, new_state):
        self.next_state = new_state
        self.log('Transitioning from {} to {}'.format(self.current_state.name, new_state.name))

    def update(self):
        if self._current_state is None:
            self.log('Setting currentState to startState: {}'.format(self.start_state.name))
            self._current_state = self.start_state
            if self.next_state is None:
                self.next_state = self._current_state

        if self.need_to_trigger_enter:
            self.log('Entering {}'.format(self._current_state.name))
            self._current_state.enter()
            self.need_to_trigger_enter = False

        if self._current_state is not self.next_state:
            self.log('Exiting {}'.format(self._current_state.name))
            self._current_state.exit()
            self._current_state = self.next_state
            self.log('Entering {}'.format(self._current_state.name))
            self._current_state.enter()
            self.cycle_count = 0

        self.cycle_count += 1
        self._current_state.update()
