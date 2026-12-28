#include "netlist.hpp"

#include <cctype>
#include <set>

namespace vtrace {

namespace {

const int kMaxModuleDepth = 8;

std::string to_lower(const std::string& s) {
    std::string out = s;
    for (char& c : out) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return out;
}

bool is_gnd_name(const std::string& s) {
    return to_lower(s) == "gnd";
}

std::string passive_category(const std::string& ref) {
    if (ref.empty()) {
        return "other";
    }
    char c = static_cast<char>(std::toupper(static_cast<unsigned char>(ref[0])));
    switch (c) {
        case 'R': return "resistor";
        case 'C': return "capacitor";
        case 'L': return "inductor";
        default: return "other";
    }
}

struct PendingPin {
    std::string text;
    int line;
};

struct Item {
    enum class Kind { NetNode, Pin, Series, Group };
    Kind kind;
    std::string text;
    std::vector<std::string> members;
    int line;

    Item() : kind(Kind::NetNode), line(0) {}
};

struct Builder {
    const ParseResult& parsed;
    const PartsDb& db;
    Netlist& nl;

    std::map<std::string, std::size_t> comp_index;
    std::set<std::string> valid_refs;
    std::map<std::string, std::string> port_alias;
    std::map<std::string, std::string> parent;
    std::vector<Connection> extra_conns;
    std::vector<std::string> net_order;
    std::set<std::string> net_seen;

    explicit Builder(const ParseResult& p, const PartsDb& d, Netlist& n)
        : parsed(p), db(d), nl(n) {}

    void run() {
        for (const PowerDecl& p : parsed.circuit.powers) {
            nl.rails[p.name] = p.voltage;
        }
        collect_components(parsed.circuit.components, "", 0, nullptr);
        for (const Connection& c : parsed.circuit.connections) {
            resolve_chain(c);
        }
        for (const Connection& c : extra_conns) {
            resolve_chain(c);
        }
        relabel();
    }

    std::string find_root(const std::string& x) {
        auto it = parent.find(x);
        if (it == parent.end()) {
            parent[x] = x;
            return x;
        }
        if (it->second != x) {
            it->second = find_root(it->second);
        }
        return it->second;
    }

    void unite(const std::string& a, const std::string& b) {
        std::string ra = find_root(a);
        std::string rb = find_root(b);
        if (ra != rb) {
            parent[ra] = rb;
        }
    }

    void register_net(const std::string& name) {
        if (net_seen.insert(name).second) {
            net_order.push_back(name);
        }
    }

    void diag(const std::string& message) {
        nl.diags.push_back(message);
    }

    const ModuleDef* find_module(const std::string& name) const {
        for (const ModuleDef& m : parsed.modules) {
            if (m.name == name) {
                return &m;
            }
        }
        return nullptr;
    }

    void collect_components(const std::vector<ComponentDecl>& decls,
                            const std::string& prefix, int depth,
                            const std::map<std::string, double>* params) {
        for (const ComponentDecl& d : decls) {
            std::string ref = prefix + d.ref;
            if (d.kind == CompKind::ModuleInst) {
                expand_module(d, ref, depth, params);
                continue;
            }
            NetlistComp c;
            c.ref = ref;
            c.decl_line = d.line;
            c.decl_col = d.col;
            c.is_passive = d.kind == CompKind::Passive;
            c.value = d.value;
            for (const Attr& a : d.attrs) {
                if (a.value.kind == AttrValue::Kind::Num) {
                    c.num_attrs[a.name] = a.value.num;
                } else if (a.value.kind == AttrValue::Kind::Str) {
                    c.str_attrs[a.name] = a.value.str;
                } else {
                    c.str_attrs[a.name] = a.value.flag ? "true" : "false";
                }
            }
            if (d.kind == CompKind::Part) {
                c.part_name = d.part_name;
                const PartDef* p = db.find(d.part_name);
                if (p == nullptr) {
                    diag("unknown part '" + d.part_name + "' for " + ref);
                    c.category = "unknown";
                } else {
                    c.category = p->category;
                }
                auto mp = c.num_attrs.find("max_power");
                if (mp != c.num_attrs.end()) {
                    c.max_power_w = mp->second;
                } else {
                    c.max_power_w = p != nullptr ? p->max_power_w : 0.0;
                }
            } else {
                c.category = passive_category(d.ref);
                auto mp = c.num_attrs.find("max_power");
                if (mp != c.num_attrs.end()) {
                    c.max_power_w = mp->second;
                } else if (c.category == "resistor") {
                    c.max_power_w = 0.1;
                } else {
                    c.max_power_w = 0.0;
                }
            }
            if (d.value_is_param) {
                if (params == nullptr) {
                    diag("parameter reference '" + d.param_name + "' outside a module body");
                } else {
                    auto it = params->find(to_lower(d.param_name));
                    if (it == params->end()) {
                        diag("unknown parameter '" + d.param_name + "' for " + ref);
                    } else {
                        c.value = it->second;
                    }
                }
            }
            comp_index[ref] = nl.comps.size();
            valid_refs.insert(ref);
            nl.comps.push_back(c);
        }
    }

    void expand_module(const ComponentDecl& d, const std::string& inst_ref,
                       int depth, const std::map<std::string, double>* params) {
        if (depth >= kMaxModuleDepth) {
            diag("module recursion too deep at " + inst_ref);
            return;
        }
        const ModuleDef* md = find_module(d.part_name);
        if (md == nullptr) {
            diag("unknown module '" + d.part_name + "' for " + inst_ref);
            return;
        }
        std::map<std::string, double> module_params;
        for (const ModuleParam& p : md->params) {
            module_params[to_lower(p.name)] = p.value;
        }
        for (const Attr& a : d.attrs) {
            auto it = module_params.find(to_lower(a.name));
            if (it == module_params.end()) {
                diag("unknown parameter '" + a.name + "' for module '" + md->name + "'");
                continue;
            }
            if (a.value.kind != AttrValue::Kind::Num) {
                diag("parameter '" + a.name + "' must be numeric");
                continue;
            }
            it->second = a.value.num;
        }
        std::set<std::string> ports;
        std::set<std::string> module_refs;
        for (const ComponentDecl& cd : md->components) {
            module_refs.insert(cd.ref);
        }
        for (const Connection& conn : md->connections) {
            for (const ConnChainElem& e : conn.elems) {
                if (e.kind == ConnChainElem::Kind::Ref && e.name.find('.') == std::string::npos) {
                    if (!module_refs.count(e.name)) {
                        ports.insert(e.name);
                    }
                }
            }
        }
        for (const std::string& port : ports) {
            port_alias[inst_ref + "." + port] = port;
        }
        valid_refs.insert(inst_ref);

        std::vector<Connection> saved_extra;
        saved_extra.swap(extra_conns);
        collect_components(md->components, inst_ref + ".", depth + 1, &module_params);
        for (const Connection& conn : md->connections) {
            Connection rewritten;
            rewritten.line = conn.line;
            rewritten.col = conn.col;
            for (const ConnChainElem& e : conn.elems) {
                ConnChainElem ne = e;
                if (ne.kind == ConnChainElem::Kind::Ref) {
                    if (module_refs.count(ne.name)) {
                        ne.name = inst_ref + "." + ne.name;
                    }
                } else {
                    for (std::string& m : ne.members) {
                        if (module_refs.count(m)) {
                            m = inst_ref + "." + m;
                        }
                    }
                }
                rewritten.elems.push_back(ne);
            }
            extra_conns.push_back(rewritten);
        }
        /* Nested instantiations pushed their own connections first; keep the
           outer module's connections in declaration order. */
        std::vector<Connection> nested;
        nested.swap(extra_conns);
        extra_conns.swap(saved_extra);
        for (Connection& c : nested) {
            extra_conns.push_back(c);
        }
        (void)params;
    }

    void attach_pin(const std::string& text, const std::string& net, int line) {
        std::size_t dot = text.find('.');
        if (dot == std::string::npos || dot + 1 >= text.size()) {
            diag("malformed pin reference '" + text + "'");
            return;
        }
        std::string ref = text.substr(0, dot);
        std::string pin_name = text.substr(dot + 1);
        if (!valid_refs.count(ref)) {
            diag("unknown component reference '" + ref + "' in connection");
        }
        auto alias = port_alias.find(text);
        if (alias != port_alias.end()) {
            unite(net, alias->second);
        }
        NetlistPin p;
        p.ref = ref;
        p.pin = pin_name;
        p.net = net;
        p.line = line;
        nl.pins.push_back(p);
    }

    std::vector<Item> classify(const Connection& c) {
        std::vector<Item> items;
        for (const ConnChainElem& e : c.elems) {
            if (e.kind == ConnChainElem::Kind::Group) {
                Item it;
                it.kind = Item::Kind::Group;
                it.members = e.members;
                it.line = e.line;
                items.push_back(it);
                continue;
            }
            const std::string& name = e.name;
            Item it;
            it.line = e.line;
            if (nl.rails.count(name)) {
                it.kind = Item::Kind::NetNode;
                it.text = name;
            } else if (is_gnd_name(name)) {
                it.kind = Item::Kind::NetNode;
                it.text = name;
            } else if (comp_index.count(name)) {
                it.kind = Item::Kind::Series;
                it.text = name;
            } else if (name.find('.') != std::string::npos) {
                it.kind = Item::Kind::Pin;
                it.text = name;
            } else {
                it.kind = Item::Kind::NetNode;
                it.text = name;
            }
            items.push_back(it);
        }
        return items;
    }

    void resolve_chain(const Connection& c) {
        std::vector<Item> items = classify(c);
        std::string cur_net;
        std::vector<PendingPin> pending_pins;
        std::vector<std::size_t> pending_series;
        Item::Kind prev_kind = Item::Kind::Pin;
        bool have_prev = false;

        for (const Item& it : items) {
            if (it.kind == Item::Kind::NetNode) {
                if (have_prev && prev_kind == Item::Kind::NetNode && !cur_net.empty()) {
                    NetlistShort s;
                    s.net_a = cur_net;
                    s.net_b = it.text;
                    s.line = it.line;
                    nl.shorts.push_back(s);
                }
                for (std::size_t ci : pending_series) {
                    nl.comps[ci].net_b = it.text;
                }
                pending_series.clear();
                for (const PendingPin& pp : pending_pins) {
                    attach_pin(pp.text, it.text, pp.line);
                }
                pending_pins.clear();
                register_net(it.text);
                if (is_gnd_name(it.text)) {
                    nl.has_gnd = true;
                    nl.gnd_net = it.text;
                }
                cur_net = it.text;
            } else if (it.kind == Item::Kind::Pin) {
                if (!cur_net.empty()) {
                    attach_pin(it.text, cur_net, it.line);
                } else {
                    PendingPin pp;
                    pp.text = it.text;
                    pp.line = it.line;
                    pending_pins.push_back(pp);
                }
            } else {
                std::string left;
                if (!cur_net.empty()) {
                    left = cur_net;
                } else if (!pending_pins.empty()) {
                    left = pending_pins.front().text;
                    register_net(left);
                    for (const PendingPin& pp : pending_pins) {
                        attach_pin(pp.text, left, pp.line);
                    }
                    pending_pins.clear();
                } else {
                    diag("cannot resolve net before " + it.text);
                    prev_kind = it.kind;
                    have_prev = true;
                    continue;
                }
                std::vector<std::size_t> targets;
                if (it.kind == Item::Kind::Series) {
                    auto ci = comp_index.find(it.text);
                    if (ci == comp_index.end()) {
                        diag("unknown component '" + it.text + "'");
                    } else {
                        targets.push_back(ci->second);
                    }
                } else {
                    for (const std::string& m : it.members) {
                        auto ci = comp_index.find(m);
                        if (ci == comp_index.end()) {
                            diag("unknown component '" + m + "' in parallel group");
                        } else {
                            targets.push_back(ci->second);
                        }
                    }
                }
                for (std::size_t ci : targets) {
                    register_net(left);
                    nl.comps[ci].net_a = left;
                    pending_series.push_back(ci);
                }
                cur_net.clear();
            }
            prev_kind = it.kind;
            have_prev = true;
        }

        std::string tail_net;
        for (std::size_t ci : pending_series) {
            if (tail_net.empty()) {
                if (pending_pins.empty()) {
                    diag("cannot resolve net after " + nl.comps[ci].ref);
                    continue;
                }
                tail_net = pending_pins.front().text;
                register_net(tail_net);
            }
            nl.comps[ci].net_b = tail_net;
        }
        if (!pending_pins.empty()) {
            if (tail_net.empty()) {
                tail_net = pending_pins.front().text;
                register_net(tail_net);
            }
            for (const PendingPin& pp : pending_pins) {
                attach_pin(pp.text, tail_net, pp.line);
            }
        }
    }

    void relabel() {
        std::vector<std::string> new_nets;
        std::set<std::string> added;
        for (const std::string& net : net_order) {
            std::string root = find_root(net);
            if (added.insert(root).second) {
                new_nets.push_back(root);
            }
        }
        nl.nets = new_nets;
        for (NetlistPin& p : nl.pins) {
            p.net = find_root(p.net);
        }
        for (NetlistComp& c : nl.comps) {
            if (!c.net_a.empty()) {
                c.net_a = find_root(c.net_a);
            }
            if (!c.net_b.empty()) {
                c.net_b = find_root(c.net_b);
            }
        }
        for (NetlistShort& s : nl.shorts) {
            s.net_a = find_root(s.net_a);
            s.net_b = find_root(s.net_b);
        }
        std::map<std::string, double> new_rails;
        for (const auto& kv : nl.rails) {
            new_rails[find_root(kv.first)] = kv.second;
        }
        nl.rails = new_rails;
        if (nl.has_gnd) {
            nl.gnd_net = find_root(nl.gnd_net);
        }
    }
};

}  /* namespace */

bool vt_build_netlist(const ParseResult& parsed, const PartsDb& db, Netlist& out) {
    out = Netlist();
    out.circuit_line = parsed.circuit.line;
    Builder builder(parsed, db, out);
    builder.run();
    return true;
}

const NetlistComp* vt_netlist_find_comp(const Netlist& nl, const std::string& ref) {
    for (const NetlistComp& c : nl.comps) {
        if (c.ref == ref) {
            return &c;
        }
    }
    return nullptr;
}

std::vector<const NetlistPin*> vt_netlist_pins_on(const Netlist& nl,
                                                  const std::string& net) {
    std::vector<const NetlistPin*> out;
    for (const NetlistPin& p : nl.pins) {
        if (p.net == net) {
            out.push_back(&p);
        }
    }
    return out;
}

}  /* namespace vtrace */