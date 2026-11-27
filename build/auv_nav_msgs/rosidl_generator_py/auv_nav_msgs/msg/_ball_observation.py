# generated from rosidl_generator_py/resource/_idl.py.em
# with input from auv_nav_msgs:msg/BallObservation.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import math  # noqa: E402, I100

# Member 'position_covariance'
import numpy  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_BallObservation(type):
    """Metaclass of message 'BallObservation'."""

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
                'auv_nav_msgs.msg.BallObservation')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__ball_observation
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__ball_observation
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__ball_observation
            cls._TYPE_SUPPORT = module.type_support_msg__msg__ball_observation
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__ball_observation

            from builtin_interfaces.msg import Time
            if Time.__class__._TYPE_SUPPORT is None:
                Time.__class__.__import_type_support__()

            from geometry_msgs.msg import Point
            if Point.__class__._TYPE_SUPPORT is None:
                Point.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class BallObservation(metaclass=Metaclass_BallObservation):
    """Message class 'BallObservation'."""

    __slots__ = [
        '_observed_at',
        '_camera',
        '_label',
        '_context',
        '_flare_colour',
        '_position',
        '_position_covariance',
        '_pixel_u',
        '_pixel_v',
        '_pixel_radius',
        '_confidence',
        '_method',
    ]

    _fields_and_field_types = {
        'observed_at': 'builtin_interfaces/Time',
        'camera': 'string',
        'label': 'string',
        'context': 'string',
        'flare_colour': 'string',
        'position': 'geometry_msgs/Point',
        'position_covariance': 'double[9]',
        'pixel_u': 'double',
        'pixel_v': 'double',
        'pixel_radius': 'double',
        'confidence': 'double',
        'method': 'string',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['builtin_interfaces', 'msg'], 'Time'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.NamespacedType(['geometry_msgs', 'msg'], 'Point'),  # noqa: E501
        rosidl_parser.definition.Array(rosidl_parser.definition.BasicType('double'), 9),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        from builtin_interfaces.msg import Time
        self.observed_at = kwargs.get('observed_at', Time())
        self.camera = kwargs.get('camera', str())
        self.label = kwargs.get('label', str())
        self.context = kwargs.get('context', str())
        self.flare_colour = kwargs.get('flare_colour', str())
        from geometry_msgs.msg import Point
        self.position = kwargs.get('position', Point())
        if 'position_covariance' not in kwargs:
            self.position_covariance = numpy.zeros(9, dtype=numpy.float64)
        else:
            self.position_covariance = kwargs.get('position_covariance')
        self.pixel_u = kwargs.get('pixel_u', float())
        self.pixel_v = kwargs.get('pixel_v', float())
        self.pixel_radius = kwargs.get('pixel_radius', float())
        self.confidence = kwargs.get('confidence', float())
        self.method = kwargs.get('method', str())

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
        if self.observed_at != other.observed_at:
            return False
        if self.camera != other.camera:
            return False
        if self.label != other.label:
            return False
        if self.context != other.context:
            return False
        if self.flare_colour != other.flare_colour:
            return False
        if self.position != other.position:
            return False
        if any(self.position_covariance != other.position_covariance):
            return False
        if self.pixel_u != other.pixel_u:
            return False
        if self.pixel_v != other.pixel_v:
            return False
        if self.pixel_radius != other.pixel_radius:
            return False
        if self.confidence != other.confidence:
            return False
        if self.method != other.method:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def observed_at(self):
        """Message field 'observed_at'."""
        return self._observed_at

    @observed_at.setter
    def observed_at(self, value):
        if __debug__:
            from builtin_interfaces.msg import Time
            assert \
                isinstance(value, Time), \
                "The 'observed_at' field must be a sub message of type 'Time'"
        self._observed_at = value

    @builtins.property
    def camera(self):
        """Message field 'camera'."""
        return self._camera

    @camera.setter
    def camera(self, value):
        if __debug__:
            assert \
                isinstance(value, str), \
                "The 'camera' field must be of type 'str'"
        self._camera = value

    @builtins.property
    def label(self):
        """Message field 'label'."""
        return self._label

    @label.setter
    def label(self, value):
        if __debug__:
            assert \
                isinstance(value, str), \
                "The 'label' field must be of type 'str'"
        self._label = value

    @builtins.property
    def context(self):
        """Message field 'context'."""
        return self._context

    @context.setter
    def context(self, value):
        if __debug__:
            assert \
                isinstance(value, str), \
                "The 'context' field must be of type 'str'"
        self._context = value

    @builtins.property
    def flare_colour(self):
        """Message field 'flare_colour'."""
        return self._flare_colour

    @flare_colour.setter
    def flare_colour(self, value):
        if __debug__:
            assert \
                isinstance(value, str), \
                "The 'flare_colour' field must be of type 'str'"
        self._flare_colour = value

    @builtins.property
    def position(self):
        """Message field 'position'."""
        return self._position

    @position.setter
    def position(self, value):
        if __debug__:
            from geometry_msgs.msg import Point
            assert \
                isinstance(value, Point), \
                "The 'position' field must be a sub message of type 'Point'"
        self._position = value

    @builtins.property
    def position_covariance(self):
        """Message field 'position_covariance'."""
        return self._position_covariance

    @position_covariance.setter
    def position_covariance(self, value):
        if isinstance(value, numpy.ndarray):
            assert value.dtype == numpy.float64, \
                "The 'position_covariance' numpy.ndarray() must have the dtype of 'numpy.float64'"
            assert value.size == 9, \
                "The 'position_covariance' numpy.ndarray() must have a size of 9"
            self._position_covariance = value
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
                 len(value) == 9 and
                 all(isinstance(v, float) for v in value) and
                 all(not (val < -1.7976931348623157e+308 or val > 1.7976931348623157e+308) or math.isinf(val) for val in value)), \
                "The 'position_covariance' field must be a set or sequence with length 9 and each value of type 'float' and each double in [-179769313486231570814527423731704356798070567525844996598917476803157260780028538760589558632766878171540458953514382464234321326889464182768467546703537516986049910576551282076245490090389328944075868508455133942304583236903222948165808559332123348274797826204144723168738177180919299881250404026184124858368.000000, 179769313486231570814527423731704356798070567525844996598917476803157260780028538760589558632766878171540458953514382464234321326889464182768467546703537516986049910576551282076245490090389328944075868508455133942304583236903222948165808559332123348274797826204144723168738177180919299881250404026184124858368.000000]"
        self._position_covariance = numpy.array(value, dtype=numpy.float64)

    @builtins.property
    def pixel_u(self):
        """Message field 'pixel_u'."""
        return self._pixel_u

    @pixel_u.setter
    def pixel_u(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'pixel_u' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'pixel_u' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._pixel_u = value

    @builtins.property
    def pixel_v(self):
        """Message field 'pixel_v'."""
        return self._pixel_v

    @pixel_v.setter
    def pixel_v(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'pixel_v' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'pixel_v' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._pixel_v = value

    @builtins.property
    def pixel_radius(self):
        """Message field 'pixel_radius'."""
        return self._pixel_radius

    @pixel_radius.setter
    def pixel_radius(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'pixel_radius' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'pixel_radius' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._pixel_radius = value

    @builtins.property
    def confidence(self):
        """Message field 'confidence'."""
        return self._confidence

    @confidence.setter
    def confidence(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'confidence' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'confidence' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._confidence = value

    @builtins.property
    def method(self):
        """Message field 'method'."""
        return self._method

    @method.setter
    def method(self, value):
        if __debug__:
            assert \
                isinstance(value, str), \
                "The 'method' field must be of type 'str'"
        self._method = value
