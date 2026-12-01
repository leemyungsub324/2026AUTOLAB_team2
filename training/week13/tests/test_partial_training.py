import numpy as np
import pytest
import torch

from label_geometry.camera import grid_to_ground
from train_resnet18_masked_v2 import masked_loss, reflect, target_mask
from train_resnet18_week13 import WaypointResNet18


def test_unobserved_coordinates_have_no_loss_or_gradient():
    pred = torch.zeros(1, 7, 2, requires_grad=True)
    truth = torch.full((1, 7, 2), 10000.)
    truth[0, 0] = torch.tensor([.1, .2])
    mask = torch.zeros(1, 7, dtype=torch.bool)
    mask[0, 0] = True
    loss = masked_loss(pred, truth, mask, torch.ones(1))
    assert float(loss.detach()) == pytest.approx((.075 + 2 * .175) / 3)
    loss.backward()
    assert torch.count_nonzero(pred.grad[:, 1:]) == 0
    assert torch.count_nonzero(pred.grad[:, 0]) == 2


def test_no_observed_targets_are_rejected():
    with pytest.raises(ValueError, match='no observed'):
        masked_loss(torch.zeros(1, 7, 2), torch.zeros(1, 7, 2),
                    torch.zeros(1, 7, dtype=torch.bool), torch.ones(1))


def test_partial_csv_does_not_treat_missing_targets_as_observed_zero():
    row = {f'valid_{i}': '0' for i in range(1, 8)}
    row.update(valid_1='1', x1='1.0', y1='-0.2')
    xy, mask = target_mask(row)
    assert mask.tolist() == [True, False, False, False, False, False, False]
    np.testing.assert_allclose(xy[0], [1., -.2])


def test_malformed_mask_is_rejected():
    with pytest.raises(ValueError, match='0 or 1'):
        target_mask({'valid_1': 'yes'})


@pytest.mark.parametrize('column', [0, 120, 149, 150, 299])
def test_reflection_matches_camera_pixel_centres(column):
    image = np.zeros((380, 300, 3), np.uint8)
    image[200, column] = 255
    grid = ([.2, 4.], [-1.5, 1.5], .01)
    original = grid_to_ground(np.array([200]), np.array([column]), *grid)
    mirrored, xy = reflect(image, original)
    expected = grid_to_ground(np.array([200]), np.array([299 - column]), *grid)
    np.testing.assert_allclose(xy, expected, atol=1e-12)
    assert mirrored[200, 299 - column, 0] == 255
    recovered, points = reflect(mirrored, xy)
    np.testing.assert_array_equal(recovered, image)
    np.testing.assert_allclose(points, original)


def test_model_accepts_deployment_shape_without_pretrained_download():
    torch.set_num_threads(2)
    net = WaypointResNet18().eval()
    with torch.no_grad():
        result = net(torch.zeros(1, 3, 380, 300))
    assert result.shape == (1, 14)
    assert torch.isfinite(result).all()
