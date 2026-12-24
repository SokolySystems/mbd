//! Heat carried by a flow: a duct, a heated skin, a blown panel.
//!
//! A stream of mass flow `ṁ` and specific heat `c_p` has the capacity rate `ṁ c_p`, in
//! W/K. Passing through a node it mixes with, it comes in at its inlet temperature and
//! goes out at the node's, and what it loses the node gains:
//!
//! ```text
//! Q = ṁ c_p (T_in − T_node)
//! ```
//!
//! An advective link is that stream taken from one node of a thermal network to
//! another: the node the flow comes from is the upstream node, its temperature is the
//! inlet temperature, and the heat goes to the downstream node. The flow does not act
//! on the node it leaves, because what is drawn from a node is at that node's own
//! temperature; the stream that refills the upstream node is another link, or the
//! node's own heat load. Heat goes only with the flow, which is what sets this link
//! apart from a conductance, where it goes both ways. A flow that goes round between
//! two nodes, out by one link and back by another, moves `ṁ c_p (T_a − T_b)` from one
//! to the other and keeps their energy.
//!
//! The links stand beside the network and leave it as it is: their heat is worked out
//! from the temperatures the nodes have now and handed to the step of the network with
//! the other heat loads. That makes them explicit, so a step `dt` should keep
//! `dt · Σ ṁ c_p` of the streams into a node well below its heat capacity.

use alloc::vec::Vec;

use mbd_core::{ComponentId, ThermalLoad};

use super::ThermalNetwork;
use crate::error::{
    SystemsError, check_finite, check_non_negative, check_positive, check_unit_interval,
};

/// A flow that carries heat from one node of a [`ThermalNetwork`] to another.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AdvectiveLinkSpec {
    /// Node the flow leaves when `mass_flow_kg_s` is positive.
    pub from: ComponentId,
    /// Node the flow enters when `mass_flow_kg_s` is positive.
    pub to: ComponentId,
    /// Mass flow from `from` to `to`, kg/s; negative when it goes from `to` to `from`.
    pub mass_flow_kg_s: f64,
    /// Specific heat of the fluid at constant pressure, J/(kg·K).
    pub specific_heat_j_kg_k: f64,
}

impl AdvectiveLinkSpec {
    /// Refuses a link from a node to itself, a flow that is not finite and a specific
    /// heat that is not finite and positive.
    pub fn validate(&self) -> Result<(), SystemsError> {
        if self.from == self.to {
            return Err(SystemsError::InvalidConfig {
                detail: alloc::format!("advective link connects node {} to itself", self.from.0),
            });
        }
        check_finite("advective_link.mass_flow_kg_s", self.mass_flow_kg_s)?;
        check_positive(
            "advective_link.specific_heat_j_kg_k",
            self.specific_heat_j_kg_k,
        )?;
        Ok(())
    }
}

/// What an advective link carries at the temperatures its nodes have now.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AdvectiveLinkHeat {
    /// Node the flow comes from: `from` for a positive or zero flow, `to` for a
    /// negative one.
    pub upstream: ComponentId,
    /// Node the flow goes to, which is the node that takes the heat.
    pub downstream: ComponentId,
    /// Heat the flow gives the downstream node, W: the mass flow times the specific
    /// heat times the temperature of the upstream node above the downstream node.
    /// Negative when the upstream node is the colder one.
    pub heat_w: f64,
}

/// A stream that enters a heat exchanger, a junction or a node.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeatStream {
    /// Mass flow, kg/s; zero for a stream that has stopped.
    pub mass_flow_kg_s: f64,
    /// Specific heat of the fluid at constant pressure, J/(kg·K).
    pub specific_heat_j_kg_k: f64,
    /// Temperature the stream comes in at, K.
    pub inlet_k: f64,
}

impl HeatStream {
    /// Refuses a flow that is negative or not finite, and a specific heat or an inlet
    /// temperature that is not finite and positive.
    pub fn validate(&self) -> Result<(), SystemsError> {
        check_non_negative("heat_stream.mass_flow_kg_s", self.mass_flow_kg_s)?;
        check_positive(
            "heat_stream.specific_heat_j_kg_k",
            self.specific_heat_j_kg_k,
        )?;
        check_positive("heat_stream.inlet_k", self.inlet_k)?;
        Ok(())
    }
}

/// A heat exchanger between two streams, by its effectiveness.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeatExchangerSpec {
    /// Effectiveness, 0 to 1: the heat exchanged over the most that could be, which is
    /// the smaller capacity rate times the difference of the inlet temperatures.
    pub effectiveness: f64,
}

impl HeatExchangerSpec {
    /// Refuses an effectiveness outside 0 to 1.
    pub fn validate(&self) -> Result<(), SystemsError> {
        check_unit_interval("heat_exchanger.effectiveness", self.effectiveness)?;
        Ok(())
    }
}

/// What a heat exchanger does to its two streams.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeatExchangerOutput {
    /// Heat that goes from the first stream to the second, W; negative when the second
    /// stream is the hotter one.
    pub heat_w: f64,
    /// Temperature the first stream leaves at, K.
    pub first_outlet_k: f64,
    /// Temperature the second stream leaves at, K.
    pub second_outlet_k: f64,
}

/// The heat one advective link carries, from the temperatures its two nodes have now.
///
/// `heat_w = |ṁ| c_p (T_upstream − T_downstream)`, where the sign of the mass flow
/// says which node is upstream. A zero flow carries nothing.
pub fn evaluate_advective_link(
    network: &ThermalNetwork,
    link: &AdvectiveLinkSpec,
) -> Result<AdvectiveLinkHeat, SystemsError> {
    link.validate()?;
    let from_k = network.temperature_k(link.from)?;
    let to_k = network.temperature_k(link.to)?;
    let (upstream, downstream, upstream_k, downstream_k) = if link.mass_flow_kg_s < 0.0 {
        (link.to, link.from, to_k, from_k)
    } else {
        (link.from, link.to, from_k, to_k)
    };
    let capacity_rate_w_k = link.mass_flow_kg_s.abs() * link.specific_heat_j_kg_k;
    let heat_w = check_finite(
        "advective_link.heat_w",
        capacity_rate_w_k * (upstream_k - downstream_k),
    )?;
    Ok(AdvectiveLinkHeat {
        upstream,
        downstream,
        heat_w,
    })
}

/// The heat loads of a set of advective links, one for each link and in their order,
/// each on the downstream node of its link.
///
/// Give them to [`ThermalNetwork::step`] with the other heat loads of the step. The
/// network itself is not changed, and a network stepped without them behaves as it
/// always did.
pub fn advective_loads(
    network: &ThermalNetwork,
    links: &[AdvectiveLinkSpec],
) -> Result<Vec<ThermalLoad>, SystemsError> {
    let mut loads = Vec::with_capacity(links.len());
    for link in links {
        let carried = evaluate_advective_link(network, link)?;
        loads.push(ThermalLoad {
            component: carried.downstream,
            heat_rate_w: carried.heat_w,
        });
    }
    Ok(loads)
}

/// Heat a stream gives a node it passes through and leaves at the node's temperature,
/// W: `ṁ c_p (T_in − T_node)`, negative when the stream is the colder.
///
/// This is an advective link whose upstream end is not a node of the network: air from
/// a duct whose temperature another model gives.
pub fn stream_heat_w(stream: &HeatStream, node_temperature_k: f64) -> Result<f64, SystemsError> {
    stream.validate()?;
    check_positive("heat_stream.node_temperature_k", node_temperature_k)?;
    check_finite(
        "heat_stream.heat_w",
        stream.mass_flow_kg_s * stream.specific_heat_j_kg_k * (stream.inlet_k - node_temperature_k),
    )
}

/// Temperature of several streams mixed into one, K: `Σ ṁ c_p T / Σ ṁ c_p`.
///
/// `None` when nothing flows: a flow that is not there has no temperature.
pub fn mixed_temperature_k(streams: &[HeatStream]) -> Result<Option<f64>, SystemsError> {
    let mut capacity_rate_w_k = 0.0;
    let mut enthalpy_rate_w = 0.0;
    for stream in streams {
        stream.validate()?;
        let rate_w_k = stream.mass_flow_kg_s * stream.specific_heat_j_kg_k;
        capacity_rate_w_k += rate_w_k;
        enthalpy_rate_w += rate_w_k * stream.inlet_k;
    }
    check_finite("heat_stream.capacity_rate_w_k", capacity_rate_w_k)?;
    check_finite("heat_stream.enthalpy_rate_w", enthalpy_rate_w)?;
    if capacity_rate_w_k > 0.0 {
        Ok(Some(enthalpy_rate_w / capacity_rate_w_k))
    } else {
        Ok(None)
    }
}

/// A heat exchanger between two streams.
///
/// With the capacity rates `C_1 = ṁ_1 c_p1` and `C_2 = ṁ_2 c_p2`:
///
/// ```text
/// Q = ε · min(C_1, C_2) · (T_1 − T_2)
/// T_1' = T_1 − Q / C_1
/// T_2' = T_2 + Q / C_2
/// ```
///
/// What one stream loses the other gains. At an effectiveness of 0 nothing is
/// exchanged; at 1 the stream of the smaller capacity rate leaves at the inlet
/// temperature of the other. A stream that has stopped exchanges nothing and keeps its
/// inlet temperature.
pub fn evaluate_heat_exchanger(
    spec: &HeatExchangerSpec,
    first: &HeatStream,
    second: &HeatStream,
) -> Result<HeatExchangerOutput, SystemsError> {
    spec.validate()?;
    first.validate()?;
    second.validate()?;
    let first_rate_w_k = first.mass_flow_kg_s * first.specific_heat_j_kg_k;
    let second_rate_w_k = second.mass_flow_kg_s * second.specific_heat_j_kg_k;
    let heat_w = check_finite(
        "heat_exchanger.heat_w",
        spec.effectiveness * first_rate_w_k.min(second_rate_w_k) * (first.inlet_k - second.inlet_k),
    )?;
    let first_outlet_k = if first_rate_w_k > 0.0 {
        first.inlet_k - heat_w / first_rate_w_k
    } else {
        first.inlet_k
    };
    let second_outlet_k = if second_rate_w_k > 0.0 {
        second.inlet_k + heat_w / second_rate_w_k
    } else {
        second.inlet_k
    };
    Ok(HeatExchangerOutput {
        heat_w,
        first_outlet_k: check_finite("heat_exchanger.first_outlet_k", first_outlet_k)?,
        second_outlet_k: check_finite("heat_exchanger.second_outlet_k", second_outlet_k)?,
    })
}
