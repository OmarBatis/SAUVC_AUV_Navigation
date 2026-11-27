"""Three-shape inference conversion from the user's already trained detector."""
import torch
from torch import nn
from .colour import SHAPES,shape_name


def shape_groups(names):
    groups = {shape:[] for shape in SHAPES}
    for i,name in names.items():
        groups[shape_name(name)].append(int(i))
    if any(not indices for indices in groups.values()):
        raise ValueError("Source checkpoint must recognize all three object shapes")
    return groups


class ThreeShapeModel(nn.Module):
    """Merge learned colour-class scores per anchor BEFORE shape-class NMS.

    This is an inference conversion, not training or a new three-neuron head.
    Original box regressions and feature weights are retained.
    """
    def __init__(self, net, groups):
        super().__init__()
        self.net = net
        self.flare = list(groups["Flare"])
        self.gate = list(groups["Gate"])
        self.drum = list(groups["Drum"])

    def forward(self, image):
        predictions = self.net(image)
        if isinstance(predictions,(tuple,list)):
            predictions = predictions[0]
        boxes = predictions[:,:4,:]
        classes = predictions[:,4:,:]
        scores = torch.cat([
            classes[:,self.flare,:].amax(dim=1,keepdim=True),
            classes[:,self.gate,:].amax(dim=1,keepdim=True),
            classes[:,self.drum,:].amax(dim=1,keepdim=True),
        ],dim=1)
        return torch.cat([boxes,scores],dim=1)
