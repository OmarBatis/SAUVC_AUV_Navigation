# generated from rosidl_generator_py/resource/_idl.py.em
# with input from auv_nav_msgs:msg/ManipulatorState.idl
# generated code does not contain a copyright notice


# Import statements for member types

# Member 'finger_positions'
import array  # noqa: E402, I100

import builtins  # noqa: E402, I100

import math  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_ManipulatorState(type):
    """Metaclass of message 'ManipulatorState'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
    }

    @classmethod
    def __import_type_support__(cls):
        try:
            from rosidl_generator_py import import_type_support
            module = import_type_support('auv_nav_msgs')
        except ImportError:
            import logging
            import traceback
            logger = logging.getLogger(
                'auv_nav_msgs.msg.ManipulatorState')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__manipulator_state
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__manipulator_state
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__manipulator_state
            cls._TYPE_SUPPORT = module.type_support_msg__msg__manipulator_state
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__manipulator_state

            from std_msgs.msg import Header
            if Header.__class__._TYPE_SUPPORT is None:
                Header.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class ManipulatorState(metaclass=Metaclass_ManipulatorState):
    """Message class 'ManipulatorState'."""

    __slots__ = [
        '_header',
        '_extension',
        '_extension_command',
        '_finger_positions',
        '_finger_command',
        '_fingers_closed',
        '_fingers_open',
        '_ball_present',
        '_visual_possession',
        '_visual_check_available',
        '_stalled',
        '_state',
        '_last_event',
    ]

    _fields_and_field_types = {
        'header': 'std_msgs/Header',
        'extension': 'double',
        'extension_command': 'double',
        'finger_positions': 'sequence<double>',
        'finger_command': 'double',
        'fingers_closed': 'boolean',
        'fingers_open': 'boolean',
        'ball_present': 'boolean',
        'visual_possession': 'boolean',
        'visual_check_available': 'boolean',
        'stalled': 'boolean',
        'state': 'string',
        'last_event': 'string',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['std_msgs', 'msg'], 'Header'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.UnboundedSequence(rosidl_parser.definition.BasicType('double')),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        from std_msgs.msg import Header
        self.header = kwargs.get('header', Header())
        self.extension = kwargs.get('extension', float())
        self.extension_command = kwargs.get('extension_command', float())
        self.finger_positions = array.array('d', kwargs.get('finger_positions', []))
        self.finger_command = kwargs.get('finger_command', float())
        self.fingers_closed = kwargs.get('fingers_closed', bool())
        self.fingers_open = kwargs.get('fingers_open', bool())
        self.ball_present = kwargs.get('ball_present', bool())
        self.visual_possession = kwargs.get('visual_possession', bool())
        self.visual_check_available = kwargs.get('visual_check_available', bool())
        self.stalled = kwargs.get('stalled', bool())
        self.state = kwargs.get('state', str())
        self.last_event = kwargs.get('last_event', str())

    def __repr__(self):
        typename = self.__class__.__module__.split('.')
        typename.pop()
        typename.append(self.__class__.__name__)
        args = []
        for s, t in zip(self.__slots__, self.SLOT_TYPES):
            field = getattr(self, s)
            fieldstr = repr(field)
            # We use Python array type for fields that can be directly stored
            # in them, and "normal" sequences for everything else.  If it is
            # a type that we store in an array, strip off the 'array' portion.
            if (
                isinstance(t, rosidl_parser.definition.AbstractSequence) and
                isinstance(t.value_type, rosidl_parser.definition.BasicType) and
                t.value_type.typename in ['float', 'double', 'int8', 'uint8', 'int16', 'uint16', 'int32', 'uint32', 'int64', 'uint64']
            ):
                if len(field) == 0:
                    fieldstr = '[]'
                else:
                    assert fieldstr.startswith('array(')
                    prefix = "array('X', "
                    suffix = ')'
                    fieldstr = fieldstr[len(prefix):-len(suffix)]
            args.append(s[1:] + '=' + fieldstr)
        return '%s(%s)' % ('.'.join(typename), ', '.join(args))

    def __eq__(self, other):
        if not isinstance(other, self.__class__):
            return False
        if self.header != other.header:
            return False
        if self.extension != other.extension:
            return False
        if self.extension_command != other.extension_command:
            return False
        if self.finger_positions != other.finger_positions:
            return False
        if self.finger_command != other.finger_command:
            return False
        if self.fingers_closed != other.fingers_closed:
            return False
        if self.fingers_open != other.fingers_open:
            return False
        if self.ball_present != other.ball_present:
            return False
        if self.visual_possession != other.visual_possession:
            return False
        if self.visual_check_available != other.visual_check_available:
            return False
        if self.stalled != other.stalled:
            return False
        if self.state != other.state:
            return False
        if self.last_event != other.last_event:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def header(self):
        """Message field 'header'."""
        return self._header

    @header.setter
    def header(self, value):
        if __debug__:
            from std_msgs.msg import Header
            assert \
                isinstance(value, Header), \
                "The 'header' field must be a sub message of type 'Header'"
        self._header = value

    @builtins.property
    def extension(self):
        """Message field 'extension'."""
        return self._extension

    @extension.setter
    def extension(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'extension' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'extension' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._extension = value

    @builtins.property
    def extension_command(self):
        """Message field 'extension_command'."""
        return self._extension_command

    @extension_command.setter
    def extension_command(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'extension_command' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'extension_command' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._extension_command = value

    @builtins.property
    def finger_positions(self):
        """Message field 'finger_positions'."""
        return self._finger_positions

    @finger_positions.setter
    def finger_positions(self, value):
        if isinstance(value, array.array):
            assert value.typecode == 'd', \
                "The 'finger_positions' array.array() must have the type code of 'd'"
            self._finger_positions = value
            return
        if __debug__:
            from collections.abc import Sequence
            from collections.abc import Set
            from collections import UserList
            from collections import UserString
            assert \
                ((isinstance(value, Sequence) or
                  isinstance(value, Set) or
                  isinstance(value, UserList)) and
                 not isinstance(value, str) and
                 not isinstance(value, UserString) and
                 all(isinstance(v, float) for v in value) and
                 all(not (val < -1.7976931348623157e+308 or val > 1.7976931348623157e+308) or math.isinf(val) for val in value)), \
                "The 'finger_positions' field must be a set or sequence and each value of type 'float' and each double in [-179769313486231570814527423731704356798070567525844996598917476803157260780028538760589558632766878171540458953514382464234321326889464182768467546703537516986049910576551282076245490090389328944075868508455133942304583236903222948165808559332123348274797826204144723168738177180919299881250404026184124858368.000000, 179769313486231570814527423731704356798070567525844996598917476803157260780028538760589558632766878171540458953514382464234321326889464182768467546703537516986049910576551282076245490090389328944075868508455133942304583236903222948165808559332123348274797826204144723168738177180919299881250404026184124858368.000000]"
        self._finger_positions = array.array('d', value)

    @builtins.property
    def finger_command(self):
        """Message field 'finger_command'."""
        return self._finger_command

    @finger_command.setter
    def finger_command(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'finger_command' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'finger_command' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._finger_command = value

    @builtins.property
    def fingers_closed(self):
        """Message field 'fingers_closed'."""
        return self._fingers_closed

    @fingers_closed.setter
    def fingers_closed(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'fingers_closed' field must be of type 'bool'"
        self._fingers_closed = value

    @builtins.property
    def fingers_open(self):
        """Message field 'fingers_open'."""
        return self._fingers_open

    @fingers_open.setter
    def fingers_open(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'fingers_open' field must be of type 'bool'"
        self._fingers_open = value

    @builtins.property
    def ball_present(self):
        """Message field 'ball_present'."""
        return self._ball_present

    @ball_present.setter
    def ball_present(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'ball_present' field must be of type 'bool'"
        self._ball_present = value

    @builtins.property
    def visual_possession(self):
        """Message field 'visual_possession'."""
        return self._visual_possession

    @visual_possession.setter
    def visual_possession(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'visual_possession' field must be of type 'bool'"
        self._visual_possession = value

    @builtins.property
    def visual_check_available(self):
        """Message field 'visual_check_available'."""
        return self._visual_check_available

    @visual_check_available.setter
    def visual_check_available(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'visual_check_available' field must be of type 'bool'"
        self._visual_check_available = value

    @builtins.property
    def stalled(self):
        """Message field 'stalled'."""
        return self._stalled

    @stalled.setter
    def stalled(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'stalled' field must be of type 'bool'"
        self._stalled = value

    @builtins.property
    def state(self):
        """Message field 'state'."""
        return self._state

    @state.setter
    def state(self, value):
        if __debug__:
            assert \
                isinstance(value, str), \
                "The 'state' field must be of type 'str'"
        self._state = value

    @builtins.property
    def last_event(self):
        """Message field 'last_event'."""
        return self._last_event

    @last_event.setter
    def last_event(self, value):
        if __debug__:
            assert \
                isinstance(value, str), \
                "The 'last_event' field must be of type 'str'"
        self._last_event = value
